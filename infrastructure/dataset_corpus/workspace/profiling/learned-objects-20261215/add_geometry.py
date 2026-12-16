"""Refine persistent geometry without changing the learned masks."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id


def main():
    """Append multi-view and merging comparisons around the measured best case."""
    path = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in path.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "persistent-005"
    )
    for name in (
        "support-3-005",
        "support-3-010",
        "visibility-070",
        "trim-005",
        "trim-010",
        "merge-030",
        "merge-050",
        "backend-no-merge",
    ):
        if any(task["provenance"]["variant"] == name for task in tasks):
            continue

        task = copy.deepcopy(original)
        extractor = task["hydra"]["active_window"]["object_extractor"]
        if name.startswith("support-3"):
            extractor["geometry"]["min_observations"] = 3
            if name.endswith("010"):
                extractor["geometry"]["voxel_size"] = 0.1
        elif name == "visibility-070":
            extractor["geometry"]["min_consistency_confidence"] = 0.7
        elif name.startswith("trim-"):
            extractor["extent_trim_fraction"] = 0.05 if name == "trim-005" else 0.1
        elif name.startswith("merge-"):
            task["hydra"]["backend"]["update_functors"]["objects"][
                "node_matcher"
            ].update(
                min_same_iou=0.3 if name == "merge-030" else 0.5, min_cross_iou=1.0
            )
        else:
            task["hydra"]["backend"]["update_functors"]["objects"]["enable_merging"] = (
                False
            )

        task["hydra"]["active_window"]["track_logger"]["log_path"] = str(
            ROOT / "tracks" / name
        )
        task["provenance"]["variant"] = name
        task["task_id"] = task_id(task)
        tasks.append(task)

    path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
