"""Append an object-geometry refinement comparison after observing inflated extents."""

import copy
import json

from hydra_python.datasets.tasks import task_id
from references import ROOT

path = ROOT / "tasks.jsonl"
tasks = [json.loads(line) for line in path.read_text().splitlines()]
existing = {task["task_id"] for task in tasks}
settings = json.loads(
    ROOT.parent.joinpath("objects/selected_shape_config.json").read_text()
)
settings.pop("verbosity", None)
for original in tasks.copy():
    if original["provenance"]["variant"] != "baseline":
        continue

    task = copy.deepcopy(original)
    task["hydra"]["active_window"]["object_extractor"].update(settings)
    task["provenance"]["variant"] = "geometry"
    task["provenance"]["motivation"] = (
        "Check inflated object extents with retained subvoxel samples, projective consistency, and 2.5% coordinate-tail trimming"
    )
    task["task_id"] = task_id(task)
    if task["task_id"] not in existing:
        tasks.append(task)
        existing.add(task["task_id"])

path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
print("Tasks", len(tasks))
