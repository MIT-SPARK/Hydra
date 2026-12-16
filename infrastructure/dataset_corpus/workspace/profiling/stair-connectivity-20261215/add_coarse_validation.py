"""Freeze a connected coarse alternative before independent validation."""

import copy
import json
from pathlib import Path

import yaml
from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Compare the connected coarse profile on the same frozen routes."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    selected = tasks[29]
    recipe = {
        "selected_task_id": selected["task_id"],
        "independent_scene": "S9hNv5qa7GM",
        "selection": "10 cm mapping with physical 25 cm clearance start, 15 cm body radius, slope limit 1 and compact 30 cm supports; lower and upper Vz landings have a raw graph path. Frozen before S9 graph scores.",
        "comparison": "final_recipe.json",
    }
    path = ROOT / "coarse_recipe.json"
    if path.exists():
        assert json.loads(path.read_text()) == recipe

    path.write_text(json.dumps(recipe, indent=2) + "\n")
    fine_yaml = ROOT / "recommended-places.yaml"
    (ROOT / "fine-agent-places.yaml").write_text(fine_yaml.read_text())
    exported = copy.deepcopy(selected["hydra"])
    exported["frontend"]["traversability_places"].pop("sinks")
    exported["paths"] = [
        name for name in exported["paths"] if "hydra_stair_audit" not in name
    ]
    (ROOT / "coarse-connected-places.yaml").write_text(
        "# Connected coarse candidate; validation results are reported separately.\n"
        + yaml.safe_dump({"hydra": exported}, sort_keys=False)
    )
    selection = json.loads((ROOT / "final_selection.json").read_text())
    ids = [selected["task_id"]]
    for parent in tasks[36:41]:
        task = copy.deepcopy(parent)
        task["hydra"] = copy.deepcopy(selected["hydra"])
        variant = "final-coarse-" + task["semantics"]["type"]
        scene = task["scene"]["scene_id"]
        task["hydra"]["frontend"]["traversability_places"]["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (scene + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="coarse-transfer",
            parent_task_id=selected["task_id"],
            navigation_agent_match=False,
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

        ids.append(task["task_id"])

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    selection["coarse_task_ids"] = ids
    selection["task_ids"] = list(dict.fromkeys(selection["task_ids"] + ids))
    (ROOT / "final_selection.json").write_text(json.dumps(selection, indent=2) + "\n")
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
