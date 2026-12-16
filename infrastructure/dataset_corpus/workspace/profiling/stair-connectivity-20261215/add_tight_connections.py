"""Refine the two remaining boundary centers after correcting body clearance."""

import copy
import json
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Compare smaller regions and a wider body with the same physical riser start."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task
        for task in tasks
        if task["provenance"]["variant"] == "physical-clearance-025"
    )
    for variant, radius, extent in (
        ("fine-body-020", 0.2, 0.3),
        ("fine-regions-020", 0.15, 0.2),
        ("fine-tight-body", 0.2, 0.2),
    ):
        task = copy.deepcopy(original)
        places = task["hydra"]["frontend"]["traversability_places"]
        places["estimator"]["clearance_radius_m"] = radius
        places["clustering"]["max_radius"] = extent
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="tight-connections",
            parent_task_id=original["task_id"],
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
