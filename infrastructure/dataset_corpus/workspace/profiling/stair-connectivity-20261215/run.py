"""Run isolated scene processes with resumable native artifacts."""

import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def _run(item):
    index, task = item
    name = task["scene"]["scene_id"] + "-" + task["provenance"]["variant"]
    if (ROOT / "results" / task["task_id"] / "study_metrics.json").exists():
        return 0

    print("START", index, name, flush=True)
    with (ROOT / "logs" / (name + ".log")).open("w") as stream:
        result = subprocess.run(
            [sys.executable, str(ROOT / "worker.py"), str(index)],
            stdout=stream,
            stderr=subprocess.STDOUT,
        )

    print("DONE", name, result.returncode, flush=True)
    return result.returncode


def main():
    """Complete pending comparisons in two independent processes."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    superseded_file = ROOT / "superseded_tasks.json"
    superseded = (
        json.loads(superseded_file.read_text()) if superseded_file.exists() else {}
    )
    with ThreadPoolExecutor(max_workers=2) as pool:
        codes = list(
            pool.map(
                _run,
                (
                    (index, task)
                    for index, task in enumerate(tasks)
                    if task["task_id"] not in superseded
                ),
            )
        )

    if any(codes):
        sys.exit(1)


if __name__ == "__main__":
    main()
