"""Run remaining tasks from the other end of the manifest."""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    """Complete pending tasks in reverse order using shared task locks."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    for index in reversed(range(len(tasks))):
        task = tasks[index]
        destination = ROOT / "results" / task["task_id"]
        if (destination / "study_metrics.json").exists():
            continue

        name = task["scene"]["dataset"] + "-" + task["provenance"]["variant"]
        print("START", index, name, flush=True)
        with (ROOT / "logs" / (name + "-secondary.log")).open("w") as stream:
            result = subprocess.run(
                [sys.executable, str(ROOT / "worker.py"), str(index)],
                stdout=stream,
                stderr=subprocess.STDOUT,
            )

        print("DONE", index, name, result.returncode, flush=True)
        if result.returncode:
            sys.exit(result.returncode)


if __name__ == "__main__":
    main()
