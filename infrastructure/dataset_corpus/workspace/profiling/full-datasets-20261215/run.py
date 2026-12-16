"""Schedule two GPUs with a strict GT-first barrier and transactional progress."""

import csv
import fcntl
import json
import os
import shutil
import subprocess
import time
from datetime import datetime, timezone

from corpus import ROOT, atomic_json, connect, now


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


def _claim(gpu):
    with connect() as connection:
        connection.execute("BEGIN IMMEDIATE")
        gt_left = connection.execute(
            "SELECT COUNT(*) FROM jobs WHERE mode='annotations' AND status IN ('pending','running')"
        ).fetchone()[0]
        mode = "annotations" if gt_left else "learned"
        row = connection.execute(
            "SELECT j.* FROM jobs j JOIN (SELECT dataset,SUM(status!='pending') AS tried FROM jobs WHERE mode=? GROUP BY dataset) p ON j.dataset=p.dataset WHERE j.mode=? AND j.status='pending' ORDER BY p.tried,j.priority LIMIT 1",
            (mode, mode),
        ).fetchone()
        if row is None:
            return None

        connection.execute(
            "UPDATE jobs SET status='running',gpu=?,started=?,finished=NULL,attempts=attempts+1 WHERE id=?",
            (gpu, now(), row["id"]),
        )
        return dict(row)


def main():
    """Run until all GT jobs are attempted, then process learned jobs."""
    with (ROOT / "controller.lock").open("w") as controller_lock:
        fcntl.flock(controller_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        metadata = json.loads((ROOT / "metadata.json").read_text())
        active = {}
        paused_software = False
        while True:
            for gpu, (process, row, log) in list(active.items()):
                code = process.poll()
                if code is None:
                    continue

                log.close()
                with connect() as connection:
                    current = connection.execute(
                        "SELECT status,attempts,error FROM jobs WHERE id=?",
                        (row["id"],),
                    ).fetchone()
                    if current["status"] == "running":
                        connection.execute(
                            "UPDATE jobs SET status='failed',finished=?,error=? WHERE id=?",
                            (
                                now(),
                                "Worker exited " + str(code) + "; see attempt log",
                                row["id"],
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
                            "UPDATE jobs SET status='pending' WHERE id=?", (row["id"],)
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
                del active[gpu]

            _recover()
            with connect() as connection:
                gt_left = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE mode='annotations' AND status IN ('pending','running')"
                ).fetchone()[0]
                left = connection.execute(
                    "SELECT COUNT(*) FROM jobs WHERE status IN ('pending','running')"
                ).fetchone()[0]
                busy = {
                    row[0]
                    for row in connection.execute(
                        "SELECT gpu FROM jobs WHERE status='running'"
                    )
                }

            busy.update(active)
            phase = "annotations" if gt_left else "learned"
            if paused_software:
                phase = "paused_software_changed"
            elif shutil.disk_usage(ROOT).free < metadata["minimum_free_bytes"]:
                phase = "paused_storage"

            if not left:
                _status(
                    "finished_with_explicit_failure_records"
                    if _failures()
                    else "complete"
                )
                print("ALL JOBS ATTEMPTED", flush=True)
                return

            if phase in ("annotations", "learned"):
                for gpu in (0, 1):
                    if gpu in busy:
                        continue

                    row = _claim(gpu)
                    if row is None:
                        continue

                    directory = ROOT / "jobs" / row["id"]
                    directory.mkdir(parents=True, exist_ok=True)
                    log = (
                        directory / ("attempt-" + str(row["attempts"] + 1) + ".log")
                    ).open("w")
                    environment = {**os.environ, "HYDRA_CORPUS_GPU": str(gpu)}
                    process = subprocess.Popen(
                        [
                            "bash",
                            str(ROOT / "env.sh"),
                            str(ROOT / "worker.py"),
                            row["id"],
                        ],
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        env=environment,
                    )
                    active[gpu] = process, row, log
                    print(
                        "START",
                        row["dataset"],
                        row["scene_id"],
                        row["mode"],
                        "gpu",
                        gpu,
                        flush=True,
                    )

            _status(phase)
            if paused_software and not active:
                return

            time.sleep(10)


def _failures():
    with connect() as connection:
        return connection.execute(
            "SELECT COUNT(*) FROM jobs WHERE status IN ('failed','blocked_input')"
        ).fetchone()[0]


if __name__ == "__main__":
    main()
