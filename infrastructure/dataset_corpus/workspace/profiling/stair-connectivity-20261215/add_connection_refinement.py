"""Address remaining boundary and tread errors on the traced stair path."""

import copy
import json
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Test clearance extent, finer treads and stricter free-space evidence."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "body-clearance-wide"
    )
    for variant in ("body-radius-020", "body-fine", "body-evidence"):
        task = copy.deepcopy(original)
        places = task["hydra"]["frontend"]["traversability_places"]
        if variant == "body-radius-020":
            places["estimator"]["clearance_radius_m"] = 0.2
        elif variant == "body-fine":
            task["hydra"]["active_window"]["volumetric_map"].update(
                voxel_size=0.05, truncation_distance=0.15
            )
            places["clustering"]["max_height_variation_m"] = 0.04
        else:
            places["estimator"]["min_clearance_fraction"] = 0.9

        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            parent_task_id=original["task_id"],
            diagnosis="Wider clearance removed most failed segments; three specific boundary/tread nodes remain on the route",
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
