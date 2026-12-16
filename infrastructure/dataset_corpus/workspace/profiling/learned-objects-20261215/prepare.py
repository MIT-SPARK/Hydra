"""Freeze learned-object debugging comparisons on the previously held-out scan."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))
from hydra_python.datasets.tasks import task_id


def main():
    """Create controlled tracker and shape ablations with native track logging."""
    source = next(
        json.loads(line)
        for line in (PILOT / "final-tasks.jsonl").read_text().splitlines()
        if json.loads(line)["scene"]["dataset"] == "3rscan"
        and json.loads(line)["provenance"]["split"] == "validation"
        and json.loads(line)["semantics"]["type"] == "yoloe"
    )
    sources = json.loads((PILOT / "build_revision.json").read_text())["sources"]
    geometry = json.loads(
        (ROOT.parent / "objects/selected_shape_config.json").read_text()
    )
    geometry.pop("verbosity", None)
    tasks = []
    for name, merge, refined, observations in (
        ("control", True, False, 5),
        ("no-merge", False, False, 5),
        ("geometry", True, True, 3),
        ("geometry-no-merge", False, True, 3),
        ("geometry-one-hit", False, True, 1),
    ):
        task = copy.deepcopy(source)
        active = task["hydra"]["active_window"]
        active["tracker"].update(
            merge_tracks=merge,
            min_num_observations=observations,
            min_voxel_hits=observations,
        )
        if refined:
            active["object_extractor"].update(geometry)

        active["track_logger"] = {
            "log_path": str(ROOT / "tracks" / name),
            "max_images_per_object": 2,
            "save_depth": True,
            "save_mask_rle": True,
            "keep_images_of_dropped_tracks": True,
        }
        task["provenance"].update(
            variant=name,
            split="debug",
            sources=sources,
            parent_task_id=source["task_id"],
            selection_scope="Former validation scene is now used for debugging; evaluate changes on separate scenes",
        )
        task["task_id"] = task_id(task)
        tasks.append(task)

    for name in ("results", "logs", "scratch", "cache", "tracks"):
        (ROOT / name).mkdir(exist_ok=True)

    manifest = ROOT / "tasks.jsonl"
    if manifest.exists() and manifest.read_text() != "".join(
        json.dumps(task) + "\n" for task in tasks
    ):
        raise RuntimeError("Refusing to overwrite frozen debugging tasks")

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("PLANNED", len(tasks), flush=True)


if __name__ == "__main__":
    main()
