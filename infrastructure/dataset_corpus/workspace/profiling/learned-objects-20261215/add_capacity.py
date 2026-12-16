"""Measure annotation reconstruction ceilings, larger weights, and public APIs."""

import copy
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id


def main():
    """Append new comparisons while preserving the original frozen selection."""
    path = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in path.read_text().splitlines()]
    calibration = next(
        task for task in tasks if task["provenance"]["variant"] == "merge-030"
    )
    references = [
        calibration,
        *[
            task
            for task in tasks
            if task["provenance"]["split"] == "transfer"
            and task["provenance"]["variant"].endswith("-improved")
        ],
    ]
    sources = {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ("hydra", "khronos", "spark_dsg", "semantic_inference")
    }
    expanded = []
    for index, original in enumerate(references):
        role = "debug" if index == 0 else original["provenance"]["role"]
        for mode in ("oracle", "larger-model"):
            name = role + "-" + mode
            task = copy.deepcopy(original)
            if mode == "oracle":
                task["semantics"] = {"type": "annotations"}
                task["hydra"]["active_window"]["tracker"]["preassociate_by_id"] = True
            else:
                task["semantics"]["model"]["model_name"] = str(
                    ROOT / "models/yoloe-26x-seg.pt"
                )

            task["provenance"].update(
                variant=name, split="capacity", role=role, sources=sources
            )
            task["hydra"]["active_window"]["track_logger"]["log_path"] = str(
                ROOT / "tracks" / name
            )
            task["task_id"] = task_id(task)
            expanded.append(task)

    task = copy.deepcopy(calibration)
    task["semantics"]["preprocessing"].update(
        implementation="public", verify_legacy_cache=True
    )
    task["provenance"].update(
        variant="public-api-reproduction", split="integration", sources=sources
    )
    task["hydra"]["active_window"]["track_logger"]["log_path"] = str(
        ROOT / "tracks/public-api-reproduction"
    )
    task["task_id"] = task_id(task)
    expanded.append(task)
    for task in expanded:
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
