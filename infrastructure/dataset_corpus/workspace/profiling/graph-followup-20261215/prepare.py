"""Freeze follow-up comparisons without changing the original pilot."""

import copy
import json
import subprocess
import sys
from pathlib import Path

PILOT = Path("/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214")
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(PILOT))

from hydra_python.datasets.tasks import task_id


def main():
    """Plan independent confidence/confirmation changes and stair resolution runs."""
    sources = json.loads((PILOT / "build_revision.json").read_text())["sources"]
    current = subprocess.check_output(
        ["git", "-C", "src/hydra", "rev-parse", "HEAD"], text=True
    ).strip()
    if sources["hydra"] != current:
        raise RuntimeError("Installed build does not match the current checkout")

    tasks = []
    controls = []
    for line in (PILOT / "final-tasks.jsonl").read_text().splitlines():
        original = json.loads(line)
        if original["provenance"]["split"] != "tuning":
            continue

        mode = original["semantics"]["type"]
        if mode == "yoloe":
            variants = [
                (f"objects-c{confidence:g}-n{confirmation}", confidence, confirmation)
                for confidence in (0.25, 0.15, 0.10)
                for confirmation in (5, 3, 2)
            ]
        elif original["scene"]["dataset"] in ("mp3d", "hm3d"):
            variants = [("stairs-v0.05", None, None)]
        else:
            continue

        controls.append(
            {
                "task_id": original["task_id"],
                "dataset": original["scene"]["dataset"],
                "mode": mode,
                "directory": str(PILOT / "results" / original["task_id"]),
            }
        )
        for name, confidence, confirmation in variants:
            task = copy.deepcopy(original)
            task["provenance"].update(
                variant=name, sources=sources, parent_task_id=original["task_id"]
            )
            if confidence is not None:
                task["semantics"]["model"]["confidence_threshold"] = confidence
                tracker = task["hydra"]["active_window"]["tracker"]
                tracker["min_num_observations"] = confirmation
                tracker["min_voxel_hits"] = confirmation
            else:
                task["hydra"]["active_window"]["volumetric_map"]["voxel_size"] = 0.05

            task["task_id"] = task_id(task)
            tasks.append(task)

    controls_for_decoupling = [
        task for task in tasks if task["provenance"]["variant"] == "objects-c0.25-n5"
    ]
    for original in controls_for_decoupling:
        task = copy.deepcopy(original)
        task["provenance"].update(
            variant="objects-c0.25-observations3-hits5", experiment="decoupled"
        )
        task["hydra"]["active_window"]["tracker"]["min_num_observations"] = 3
        task["task_id"] = task_id(task)
        tasks.append(task)

    manifest = ROOT / "tasks.jsonl"
    if manifest.exists():
        previous = [json.loads(line) for line in manifest.read_text().splitlines()]
        if previous != tasks[: len(previous)]:
            raise RuntimeError("Task preparation would change a frozen comparison")

    for name in ("results", "scratch", "logs"):
        (ROOT / name).mkdir(exist_ok=True)

    (ROOT / "tasks.jsonl").write_text(
        "".join(json.dumps(task) + "\n" for task in tasks)
    )
    (ROOT / "controls.json").write_text(json.dumps(controls, indent=2))
    (ROOT / "build_revision.json").write_text(
        json.dumps({"sources": sources}, indent=2)
    )
    print("PLANNED", len(tasks), "CONTROLS", len(controls))


if __name__ == "__main__":
    main()
