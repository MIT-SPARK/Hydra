"""Separate compact support regions from additional stair observation coverage."""

import copy
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
from hydra_python.datasets.tasks import task_id
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent


def _sweep(task):
    options = task["scene"]["options"]
    poses = np.asarray(options["resolved_trajectory"])
    changing = np.r_[False, np.abs(np.diff(poses[:, 1, 3])) > 0.03]
    tree = cKDTree(poses[changing, :3, 3])
    seen = set()
    augmented = []
    for pose in poses:
        augmented.append(pose)
        cell = tuple(np.round(pose[:3, 3] / 0.2).astype(int))
        if cell in seen or pose[1, 1] < 0.9999 or tree.query(pose[:3, 3])[0] > 1.0:
            continue

        seen.add(cell)
        for yaw, pitch in ((-45, -50), (45, -50), (0, -65)):
            extra = pose.copy()
            extra[:3, :3] = (
                pose[:3, :3]
                @ Rotation.from_euler("y", yaw, degrees=True).as_matrix()
                @ Rotation.from_euler("x", pitch, degrees=True).as_matrix()
            )
            augmented.append(extra)

    path = ROOT / (task["scene"]["scene_id"] + ".stair-sweep.txt")
    np.savetxt(path, np.array(augmented).reshape(-1, 16))
    options["resolved_trajectory"] = np.array(augmented).tolist()
    options["trajectory"]["poses"] = str(path)
    task["provenance"].update(
        expected_frames=len(augmented),
        stair_sweep={
            "original_frames": len(poses),
            "augmented_frames": len(augmented),
            "grid_m": 0.2,
            "stair_distance_m": 1.0,
            "yaw_pitch_degrees": [[-45, -50], [45, -50], [0, -65]],
        },
    )


def main():
    """Append small height bands with original and additional side/down views."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    originals = [
        task for task in tasks if task["provenance"]["variant"] == "ordered-v0.1"
    ]
    for variant in ("compact-bands", "stair-sweep"):
        for original in originals:
            task = copy.deepcopy(original)
            task["hydra"]["frontend"]["traversability_places"]["clustering"].update(
                max_radius=0.3, max_height_variation_m=0.09
            )
            task["hydra"]["active_window"]["min_output_separation"] = 1.0
            task["provenance"].update(
                variant=variant,
                phase="compact-support",
                parent_task_id=original["task_id"],
            )
            if variant == "stair-sweep":
                _sweep(task)

            task["hydra"]["frontend"]["traversability_places"]["sinks"][0]["path"] = (
                str(
                    ROOT
                    / "surfaces"
                    / (task["scene"]["scene_id"] + "-" + variant + ".csv")
                )
            )
            task["task_id"] = task_id(task)
            if not any(previous["task_id"] == task["task_id"] for previous in tasks):
                tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print(
        "TOTAL",
        len(tasks),
        [
            (
                task["scene"]["scene_id"],
                task["provenance"]["variant"],
                len(task["scene"]["options"]["resolved_trajectory"]),
            )
            for task in tasks[-4:]
        ],
    )


if __name__ == "__main__":
    main()
