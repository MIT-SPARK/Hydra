"""Transfer the original frozen point-support recipe without retuning it."""

import copy
import json
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Evaluate the pre-existing compact recipe on the same new house."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = tasks[14]
    selection = json.loads((ROOT / "final_selection.json").read_text())
    for parent in tasks[39:41]:
        task = copy.deepcopy(parent)
        task["hydra"] = copy.deepcopy(original["hydra"])
        variant = "initial-frozen-" + task["semantics"]["type"]
        places = task["hydra"]["frontend"]["traversability_places"]
        places["estimator"]["clearance_start_m"] = 0.2
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="initial-recipe-transfer",
            parent_task_id=original["task_id"],
            recipe="frozen_recipe.json",
            navigation_agent_match=False,
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

        if task["task_id"] not in selection["task_ids"]:
            selection["task_ids"].append(task["task_id"])

    for index in (12, 13, 14, 15, 19):
        if tasks[index]["task_id"] not in selection["task_ids"]:
            selection["task_ids"].append(tasks[index]["task_id"])

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    (ROOT / "final_selection.json").write_text(json.dumps(selection, indent=2) + "\n")
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
