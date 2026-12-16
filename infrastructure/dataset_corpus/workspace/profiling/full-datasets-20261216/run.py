"""Schedule frontend generation and one deferred backend pass with GT priority."""

import csv
import fcntl
import json
import os
import shutil
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

from corpus import ROOT, atomic_json, connect, now
from resource_limits import LIMITS


def _status(phase):
    with connect() as connection:
        counts = [
            dict(row)
            for row in connection.execute(
                "SELECT mode,dataset,status,COUNT(*) AS scenes FROM jobs GROUP BY mode,dataset,status ORDER BY mode,dataset,status"
            )
        ]
        running = [
            dict(row)
            for row in connection.execute(
                "SELECT id,dataset,scene_id,mode,gpu,started FROM jobs WHERE status='running'"
            )
        ]
        summaries = [
            dict(row)
            for row in connection.execute(
                "SELECT id,status,summary FROM jobs WHERE summary IS NOT NULL"
            )
        ]

    outputs = []
    for row in summaries:
        for output in json.loads(row["summary"])["outputs"]:
            outputs.append(
                {"job_id": row["id"], "scene_status": row["status"], **output}
            )

    for row in running:
        progress = ROOT / "jobs" / row["id"] / "progress.json"
        if progress.exists():
            row["progress"] = json.loads(progress.read_text())

    flat = [
        {
            **{
                key: value
                for key, value in row.items()
                if key not in ("counts", "warnings")
            },
            **row["counts"],
            "warnings": ";".join(row["warnings"]),
        }
        for row in outputs
    ]
    if flat:
        temporary = ROOT / "index.tmp"
        with temporary.open("w") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(flat[0]))
            writer.writeheader()
            writer.writerows(flat)

        temporary.replace(ROOT / "index.csv")

    atomic_json(
        ROOT / "progress.json",
        {
            "updated": now(),
            "phase": phase,
            "scene_counts": counts,
            "validated_graphs": len(outputs),
            "running": running,
            "free_bytes": shutil.disk_usage(ROOT).free,
            "graph_index": str(ROOT / "index.csv"),
        },
    )


def _recover():
    with connect() as connection:
        rows = list(
            connection.execute("SELECT id,started FROM jobs WHERE status='running'")
        )
        for row in rows:
            if (
                datetime.now(timezone.utc) - datetime.fromisoformat(row["started"])
            ).total_seconds() < 30:
                continue

            path = ROOT / "jobs" / row["id"] / "worker.lock"
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a") as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    continue

                connection.execute(
                    "UPDATE jobs SET status='pending',error='Recovered interrupted worker' WHERE id=?",
                    (row["id"],),
                )


def _claim(gpu, extra=False):
    with connect() as connection:
        connection.execute("BEGIN IMMEDIATE")
        gt_left = connection.execute(
            "SELECT COUNT(*) FROM jobs WHERE mode='annotations' AND status IN ('pending','running')"
        ).fetchone()[0]
        mode = "annotations" if gt_left else "learned"
        running = list(
            connection.execute("SELECT gpu,mode,role FROM jobs WHERE status='running'")
        )
        on_gpu = [row for row in running if row["gpu"] == gpu]
        cap = LIMITS.gt_workers if mode == "annotations" else LIMITS.learned_workers
        gpu_cap = LIMITS.workers_per_gpu if mode == "annotations" else 1
        if len(running) >= cap or len(on_gpu) >= gpu_cap:
            return None

        if extra:
            if mode != "annotations" or not any(
                row["role"] == "primary" for row in on_gpu
            ):
                return None
        elif any(row["role"] == "primary" for row in on_gpu):
            return None

        restriction = " AND j.dataset IN ('scannet','3rscan')" if extra else ""
        row = connection.execute(
            "SELECT j.* FROM jobs j JOIN (SELECT dataset,SUM(status!='pending') AS tried FROM jobs WHERE mode=? GROUP BY dataset) p ON j.dataset=p.dataset WHERE j.mode=? AND j.status='pending'"
            + restriction
            + " ORDER BY p.tried,j.priority LIMIT 1",
            (mode, mode),
        ).fetchone()
        if row is None:
            return None

        role = "extra GT" if extra else "primary"
        connection.execute(
            "UPDATE jobs SET status='running',gpu=?,role=?,started=?,finished=NULL,attempts=attempts+1 WHERE id=?",
            (gpu, role, now(), row["id"]),
        )
        return {**dict(row), "role": role}


def _resources():
    memory = next(
        int(line.split()[1]) * 1024
        for line in Path("/proc/meminfo").read_text().splitlines()
        if line.startswith("MemAvailable:")
    )
    query = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=index,memory.free",
            "--format=csv,noheader,nounits",
        ],
        capture_output=True,
        text=True,
        timeout=5,
        check=True,
    )
    free = {
        int(line.split(",")[0]): int(line.split(",")[1])
        for line in query.stdout.splitlines()
    }
    return {
        "available_ram_gib": memory / 1024**3,
        "load": os.getloadavg()[0],
        "gpu_free_mib": free,
    }


def _admit(gpu, extra, resources):
    if (
        resources["available_ram_gib"] < LIMITS.minimum_ram_available_gib
        or resources["load"] > LIMITS.maximum_load_average
    ):
        return False

    required_gpu_mib = LIMITS.minimum_gpu_free_mib if extra else 5500
    if resources["gpu_free_mib"].get(gpu, 0) < required_gpu_mib:
        return False

    if not extra:
        return True

    with connect() as connection:
        rows = list(
            connection.execute(
                "SELECT id FROM jobs WHERE status='running' AND gpu=?", (gpu,)
            )
        )

    for row in rows:
        path = ROOT / "jobs" / row["id"] / "progress.json"
        if not path.exists():
            return False

        progress = json.loads(path.read_text())
        if (
            progress.get("stage") != "backend"
            and progress.get("frames_encoded", 0) < LIMITS.minimum_primary_frames
        ):
            return False

    return bool(rows)


def _launch(row, gpu):
    directory = ROOT / "jobs" / row["id"]
    directory.mkdir(parents=True, exist_ok=True)
    progress = directory / "progress.json"
    if progress.exists():
        progress.rename(
            directory / f"progress-before-attempt-{row['attempts'] + 1}.json"
        )

    log = (directory / ("attempt-" + str(row["attempts"] + 1) + ".log")).open("w")
    environment = {**os.environ, "HYDRA_CORPUS_GPU": str(gpu)}
    process = subprocess.Popen(
        ["bash", str(ROOT / "env.sh"), str(ROOT / "worker.py"), row["id"]],
        stdout=log,
        stderr=subprocess.STDOUT,
        env=environment,
    )
    print(
        "START",
        row["dataset"],
        row["scene_id"],
        row["mode"],
        "gpu",
        gpu,
        row["role"],
        flush=True,
    )
    return process, row, log


def main():
    """Complete all GT scenes before learned inference with bounded GPU admission."""
    with (ROOT / "controller.lock").open("w") as controller_lock:
        fcntl.flock(controller_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        metadata = json.loads((ROOT / "metadata.json").read_text())
        active = {}
        paused_software = False
        while True:
            for job_id, (process, row, log) in list(active.items()):
                code = process.poll()
                if code is None:
                    continue

                log.close()
                with connect() as connection:
                    current = connection.execute(
                        "SELECT status,attempts,error FROM jobs WHERE id=?", (job_id,)
                    ).fetchone()
                    if current["status"] == "running":
                        connection.execute(
                            "UPDATE jobs SET status='failed',finished=?,error=? WHERE id=?",
                            (
                                now(),
                                "Worker exited " + str(code) + "; see attempt log",
                                job_id,
                            ),
                        )

                    if code == 73:
                        paused_software = True
                    elif (
                        code
                        and current["status"] != "blocked_input"
                        and current["attempts"] < 2
                    ):
                        connection.execute(
                            "UPDATE jobs SET status='pending' WHERE id=?", (job_id,)
                        )

                print(
                    "FINISHED",
                    row["dataset"],
                    row["scene_id"],
                    row["mode"],
                    "exit",
                    code,
                    flush=True,
                )
                del active[job_id]

            _recover()
            with connect() as connection:
                gt_left = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE mode='annotations' AND status IN ('pending','running')"
                ).fetchone()[0]
                left = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE status IN ('pending','running')"
                ).fetchone()[0]
                failures = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE status IN ('failed','blocked_input')"
                ).fetchone()[0]

            phase = "annotations" if gt_left else "learned"
            if paused_software:
                phase = "paused_software_changed"
            elif shutil.disk_usage(ROOT).free < metadata["minimum_free_bytes"]:
                phase = "paused_storage"

            if not left:
                _status(
                    "finished_with_explicit_failure_records" if failures else "complete"
                )
                return

            if phase in ("annotations", "learned"):
                try:
                    resources = _resources()
                    atomic_json(
                        ROOT / "admission.json", {"updated": now(), **resources}
                    )
                except (OSError, ValueError, subprocess.SubprocessError) as error:
                    print("RESOURCE_QUERY_FAILED", str(error), flush=True)
                    phase = "paused_resource_query"
                else:
                    for gpu in (0, 1):
                        for extra in (False, True):
                            if not _admit(gpu, extra, resources):
                                continue

                            row = _claim(gpu, extra)
                            if row is not None:
                                active[row["id"]] = _launch(row, gpu)

            _status(phase)
            if paused_software and not active:
                return

            time.sleep(5)


if __name__ == "__main__":
    main()
