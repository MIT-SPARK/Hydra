"""Run frozen pilot tasks in separate processes, preserving exit codes and logs."""

import json
import subprocess
import sys
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from pathlib import Path

ROOT = Path("/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214")
from evaluate import study_fingerprint


def _run(index, task):
    name = "-".join(
        [
            task["scene"]["dataset"],
            task["scene"]["scene_id"],
            task["semantics"]["type"],
            task["provenance"]["variant"],
        ]
    )
    output = ROOT / "results" / task["task_id"]
    if (output / "study_metrics.json").exists():
        saved = json.loads((output / "study_metrics.json").read_text())
        if (
            saved.get("study_version") == 3
            and saved.get("study_evaluator_sha256") == study_fingerprint()
        ):
            print("REUSE", index, name, flush=True)
            return None

    print("START", index, name, flush=True)
    suffix = "-evaluation.log" if output.exists() else ".log"
    with (ROOT / "logs" / (name + suffix)).open("w") as stream:
        result = subprocess.run(
            [sys.executable, str(ROOT / "worker.py"), str(index)],
            stdout=stream,
            stderr=subprocess.STDOUT,
        )

    if result.returncode:
        print("FAIL", name, result.returncode, flush=True)
        return {"index": index, "name": name, "returncode": result.returncode}

    summary = json.loads((output / "study_metrics.json").read_text())
    print(
        "DONE",
        index,
        name,
        "coverage",
        round(summary["places"]["reference_coverage"], 3),
        "object F1@0.25",
        summary["objects"]["aabb"]["0.25"]["visible"]["f1"],
        flush=True,
    )
    return None


def main():
    """Complete baselines first, with at most two independent pipelines."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    indices = sorted(
        range(len(tasks)),
        key=lambda i: (
            tasks[i]["provenance"]["split"] != "tuning",
            [
                "baseline",
                "coverage",
                "precision",
                "geometry",
                "connectivity",
                "multifloor",
            ].index(tasks[i]["provenance"]["variant"]),
            tasks[i]["semantics"]["type"] != "annotations",
            i,
        ),
    )
    failures = []
    pending = iter(indices)
    with ThreadPoolExecutor(max_workers=2) as pool:
        active = {}
        for _ in range(2):
            index = next(pending, None)
            if index is not None:
                active[pool.submit(_run, index, tasks[index])] = index

        while active:
            completed, _ = wait(active, return_when=FIRST_COMPLETED)
            for future in completed:
                del active[future]
                failure = future.result()
                if failure is not None:
                    failures.append(failure)

                if len(failures) >= 2:
                    continue

                index = next(pending, None)
                if index is not None:
                    active[pool.submit(_run, index, tasks[index])] = index

    (ROOT / "failures.json").write_text(json.dumps(failures, indent=2))
    if failures:
        sys.exit(1)

    subprocess.run([sys.executable, str(ROOT / "report.py"), "--plots"], check=True)


if __name__ == "__main__":
    main()
