"""Freeze a successful configuration before independent transfer measurements."""

import copy
import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))
from hydra_python.datasets.tasks import task_id
from references import build_three_rscan_reference


def main():
    """Append paired controls and frozen improvements on three other recordings."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    winner = next(
        task for task in tasks if task["provenance"]["variant"] == "merge-030"
    )
    control = tasks[0]
    chosen = {
        "task_id": winner["task_id"],
        "variant": winner["provenance"]["variant"],
        "metric": "Category-aware one-to-one F1 at 3D AABB IoU 0.25",
        "debug_scene": winner["scene"]["scene_id"],
        "independent_scores_not_used": True,
    }
    selection = ROOT / "frozen_selection.json"
    if selection.exists() and json.loads(selection.read_text()) != chosen:
        raise RuntimeError("Cannot change the frozen transfer configuration")

    selection.write_text(json.dumps(chosen, indent=2))
    (ROOT / "learned-3rscan.yaml").write_text(
        yaml.safe_dump(
            {"hydra": winner["hydra"], "semantics": winner["semantics"]},
            sort_keys=False,
        )
    )
    scenes = [
        {"scene": "5630cfd8-12bf-2860-8773-e3dde9da2aff", "role": "other-pilot"},
        *json.loads((ROOT / "validation_selection.json").read_text())["scenes"],
    ]
    for row in scenes:
        build_three_rscan_reference(
            row["scene"], winner["scene"]["options"]["category_mapping"]
        )

    for mode, original in (("control", control), ("improved", winner)):
        for row in scenes:
            name = row["role"] + "-" + mode
            if any(task["provenance"]["variant"] == name for task in tasks):
                continue

            task = copy.deepcopy(original)
            task["scene"].update(
                scene_id=row["scene"],
                path=str(Path("/mnt/mirrors/3RSCAN") / row["scene"]),
            )
            task["provenance"].update(
                variant=name,
                split="transfer",
                role=row["role"],
                selected_from_task_id=winner["task_id"],
                selection_scope="Settings frozen on original debugging scene; no transfer scores used",
            )
            task["hydra"]["active_window"]["track_logger"].update(
                log_path=str(ROOT / "tracks" / name),
                max_queue_size=0,
                max_images_per_object=1,
                keep_images_of_dropped_tracks=False,
            )
            task["task_id"] = task_id(task)
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
