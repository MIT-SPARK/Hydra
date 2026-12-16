"""Test precision controls after correcting learned-image preprocessing."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id


def main():
    """Append a small confidence and persistent-geometry sweep."""
    path = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in path.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "confirmed-5"
    )
    variants = [
        ("high-035", 0.35, 5, 0.05, 1),
        ("high-045", 0.45, 5, 0.05, 1),
        ("high-055", 0.55, 5, 0.05, 1),
        ("confirmed-6", 0.25, 6, 0.05, 1),
        ("persistent-005", 0.25, 5, 0.05, 2),
        ("persistent-010", 0.25, 5, 0.1, 2),
        ("persistent-015", 0.25, 5, 0.15, 2),
    ]
    for name, confidence, observations, voxel_size, minimum in variants:
        if any(task["provenance"]["variant"] == name for task in tasks):
            continue

        task = copy.deepcopy(original)
        task["semantics"]["model"]["confidence_threshold"] = confidence
        active = task["hydra"]["active_window"]
        active["tracker"]["min_num_observations"] = observations
        active["object_extractor"]["geometry"].update(
            voxel_size=voxel_size, min_observations=minimum
        )
        active["track_logger"]["log_path"] = str(ROOT / "tracks" / name)
        task["provenance"]["variant"] = name
        task["task_id"] = task_id(task)
        tasks.append(task)

    path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
