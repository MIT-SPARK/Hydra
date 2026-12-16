"""Isolate fragmented association and record complete native track histories."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id


def main():
    """Append controlled spatial-association experiments to the frozen manifest."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "geometry-no-merge"
    )
    variants = [
        ("control-complete-logs", "voxels", 0.05, 0.2, 5),
        ("bbox-association", "bounding_box", 0.05, 0.05, 2),
        ("coarse-voxels", "voxels", 0.15, 0.05, 2),
        ("loose-voxels", "voxels", 0.1, 0.02, 2),
        ("bbox-largest-component", "bounding_box", 0.05, 0.05, 2),
    ]
    for name, representation, voxel_size, threshold, observations in variants:
        if any(task["provenance"]["variant"] == name for task in tasks):
            continue

        task = copy.deepcopy(tasks[0] if name == "control-complete-logs" else original)
        active = task["hydra"]["active_window"]
        active["tracker"].update(
            track_by=representation,
            voxel_size=voxel_size,
            min_semantic_iou=threshold,
            min_num_observations=observations,
            min_voxel_hits=1,
        )
        if name == "control-complete-logs":
            active["tracker"]["min_voxel_hits"] = 5

        if name == "bbox-largest-component":
            active["object_extractor"]["only_largest_component"] = True

        active["track_logger"].update(
            log_path=str(ROOT / "tracks" / name),
            max_queue_size=0,
            max_images_per_object=1,
            keep_images_of_dropped_tracks=False,
        )
        active["object_extractor"]["verbosity"] = 3
        task["provenance"]["variant"] = name
        task["task_id"] = task_id(task)
        tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
