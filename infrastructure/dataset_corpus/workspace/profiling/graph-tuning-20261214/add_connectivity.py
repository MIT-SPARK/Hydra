"""Append focused place comparisons for missing stair links and observed floor area."""

import copy
import json

from hydra_python.datasets.tasks import task_id
from references import ROOT

path = ROOT / "tasks.jsonl"
tasks = [json.loads(line) for line in path.read_text().splitlines()]
existing = {task["task_id"] for task in tasks}
for original in tasks.copy():
    if (
        original["provenance"]["variant"],
        original["provenance"]["split"],
        original["semantics"]["type"],
    ) != ("baseline", "tuning", "annotations"):
        continue

    task = copy.deepcopy(original)
    places = task["hydra"]["frontend"]["traversability_places"]
    places["clustering"].update(max_radius=0.5, max_slope=3.0)
    places["estimator"]["min_clearance_fraction"] = 0.25
    task["provenance"]["variant"] = "connectivity"
    task["provenance"]["motivation"] = (
        "Allow 25 cm stair risers at 10 cm map resolution, reduce centroid shortcuts with smaller places, and test incomplete clearance evidence"
    )
    task["task_id"] = task_id(task)
    if task["task_id"] not in existing:
        tasks.append(task)
        existing.add(task["task_id"])

path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
print("Tasks", len(tasks))
