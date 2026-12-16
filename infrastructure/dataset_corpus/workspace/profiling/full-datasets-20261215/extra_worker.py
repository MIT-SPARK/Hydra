"""Use spare capacity for an additional recorded GT scene on each GPU."""

import argparse
import fcntl
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

from corpus import ROOT, atomic_json, connect, now
from resource_limits import LIMITS


def _headroom(gpu_filter=None):
    progress = ROOT / "progress.json"
    if (
        not progress.exists()
        or json.loads(progress.read_text())["phase"] != "annotations"
    ):
        return []

    memory = {
        line.split(":")[0]: int(line.split()[1]) * 1024
        for line in Path("/proc/meminfo").read_text().splitlines()
        if line.startswith("MemAvailable:")
    }
    if (
        memory["MemAvailable"] < LIMITS.minimum_ram_available_gib * 1024**3
        or os.getloadavg()[0] > LIMITS.maximum_load_average
    ):
        return []

    if shutil.disk_usage(ROOT).free < LIMITS.minimum_disk_free_gib * 1024**3:
        return []

    result = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=index,memory.free",
            "--format=csv,noheader,nounits",
        ],
        text=True,
        capture_output=True,
        check=True,
    )
    candidates = []
    with connect() as connection:
        rows = list(
            connection.execute("SELECT id,gpu,mode FROM jobs WHERE status='running'")
        )

    if (
        not 2 <= len(rows) < LIMITS.gt_workers
        or {row["gpu"] for row in rows} != {0, 1}
        or any(row["mode"] != "annotations" for row in rows)
    ):
        return []

    for line in result.stdout.splitlines():
        gpu, free = (int(value.strip()) for value in line.split(","))
        if (gpu_filter is not None and gpu != gpu_filter) or sum(
            row["gpu"] == gpu for row in rows
        ) != 1:
            continue

        row = next(row for row in rows if row["gpu"] == gpu)
        progress = ROOT / "jobs" / row["id"] / "progress.json"
        if (
            free >= LIMITS.minimum_gpu_free_mib
            and progress.exists()
            and json.loads(progress.read_text()).get("frames_encoded", 0)
            >= LIMITS.minimum_primary_frames
        ):
            candidates.append((free, gpu))

    return [gpu for _, gpu in sorted(candidates, reverse=True)]


def _claim(gpu, dataset=None):
    with connect() as connection:
        connection.execute("BEGIN IMMEDIATE")
        running = list(
            connection.execute("SELECT gpu,mode FROM jobs WHERE status='running'")
        )
        if (
            not 2 <= len(running) < LIMITS.gt_workers
            or {row["gpu"] for row in running} != {0, 1}
            or any(row["mode"] != "annotations" for row in running)
            or sum(row["gpu"] == gpu for row in running) != 1
        ):
            return None

        condition = " AND j.dataset=?" if dataset else ""
        arguments = (dataset,) if dataset else ()
        row = connection.execute(
            "SELECT j.* FROM jobs j JOIN (SELECT dataset,SUM(status!='pending') AS tried FROM jobs WHERE mode='annotations' GROUP BY dataset) p ON j.dataset=p.dataset WHERE j.mode='annotations' AND j.status='pending' AND j.dataset IN ('scannet','3rscan')"
            + condition
            + " ORDER BY p.tried,j.priority LIMIT 1",
            arguments,
        ).fetchone()
        if row is None:
            return None

        connection.execute(
            "UPDATE jobs SET status='running',gpu=?,started=?,finished=NULL,attempts=attempts+1 WHERE id=?",
            (gpu, now(), row["id"]),
        )
        return dict(row)


def main():
    """Run an extra recorded GT worker while resource margins permit."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--dataset", choices=("scannet", "3rscan"))
    parser.add_argument("--gpu", type=int, choices=(0, 1))
    arguments = parser.parse_args()
    suffix = "" if arguments.gpu is None else "-" + str(arguments.gpu)
    status_path = ROOT / ("extra-worker-progress" + suffix + ".json")
    with (ROOT / ("extra-controller" + suffix + ".lock")).open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        while True:
            with connect() as connection:
                remaining = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE mode='annotations' AND status IN ('pending','running')"
                ).fetchone()[0]

            if not remaining:
                atomic_json(
                    status_path,
                    {
                        "updated": now(),
                        "state": "GT phase finished; extra worker stopped",
                    },
                )
                return

            candidates = _headroom(arguments.gpu)
            row = _claim(candidates[0], arguments.dataset) if candidates else None
            if row is None:
                atomic_json(
                    status_path, {"updated": now(), "state": "waiting_for_headroom"}
                )
                time.sleep(10)
                continue

            gpu = candidates[0]
            directory = ROOT / "jobs" / row["id"]
            directory.mkdir(parents=True, exist_ok=True)
            atomic_json(
                status_path,
                {
                    "updated": now(),
                    "state": "running",
                    "job_id": row["id"],
                    "dataset": row["dataset"],
                    "scene_id": row["scene_id"],
                    "gpu": gpu,
                },
            )
            print(
                "START_EXTRA", row["dataset"], row["scene_id"], "GPU", gpu, flush=True
            )
            with (directory / ("attempt-" + str(row["attempts"] + 1) + ".log")).open(
                "w"
            ) as log:
                result = subprocess.run(
                    ["bash", str(ROOT / "env.sh"), str(ROOT / "worker.py"), row["id"]],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    env={**os.environ, "HYDRA_CORPUS_GPU": str(gpu)},
                )

            with connect() as connection:
                current = connection.execute(
                    "SELECT status,attempts FROM jobs WHERE id=?", (row["id"],)
                ).fetchone()
                if current["status"] == "running":
                    connection.execute(
                        "UPDATE jobs SET status='failed',finished=?,error=? WHERE id=?",
                        (
                            now(),
                            "Extra worker exited " + str(result.returncode),
                            row["id"],
                        ),
                    )

                if (
                    result.returncode
                    and current["status"] != "blocked_input"
                    and current["attempts"] < 2
                ):
                    connection.execute(
                        "UPDATE jobs SET status='pending' WHERE id=?", (row["id"],)
                    )

            atomic_json(
                status_path,
                {
                    "updated": now(),
                    "state": "finished",
                    "job_id": row["id"],
                    "returncode": result.returncode,
                },
            )
            print("FINISHED_EXTRA", row["scene_id"], result.returncode, flush=True)
            if arguments.once or result.returncode == 73:
                return

            time.sleep(10)


if __name__ == "__main__":
    main()
