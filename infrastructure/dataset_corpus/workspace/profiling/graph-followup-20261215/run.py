"""Execute independent follow-up tasks sequentially on one GPU."""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    """Run all tasks with resumable outputs and a log per task."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    failures = []
    for index, task in enumerate(tasks):
        destination = ROOT / "results" / task["task_id"]
        name = task["scene"]["dataset"] + "-" + task["provenance"]["variant"]
        if (destination / "study_metrics.json").exists():
            print("REUSE", index, name, flush=True)
            continue

        print("START", index, name, flush=True)
        with (ROOT / "logs" / (name + ".log")).open("w") as stream:
            result = subprocess.run(
                [sys.executable, str(ROOT / "worker.py"), str(index)],
                stdout=stream,
                stderr=subprocess.STDOUT,
            )

        print(
            "DONE" if result.returncode == 0 else "FAILED",
            index,
            name,
            result.returncode,
            flush=True,
        )
        if result.returncode:
            failures.append(
                {"index": index, "name": name, "returncode": result.returncode}
            )
            if len(failures) >= 2:
                break

    (ROOT / "failures.json").write_text(json.dumps(failures, indent=2))
    if failures:
        sys.exit(1)


if __name__ == "__main__":
    main()
