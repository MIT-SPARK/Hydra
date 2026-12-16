"""Freeze recorded-agent settings and validate on independent geometry."""

import copy
import json
from pathlib import Path

import yaml
from add_compact import _sweep
from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Replay full routes and score a second unseen two-floor house."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    selected = next(
        task for task in tasks if task["provenance"]["variant"] == "reference-agent"
    )
    agents = json.loads((ROOT / "navigation_agents.json").read_text())
    fresh = json.loads((ROOT / "transfer_route_2.json").read_text())["scene"]
    recipe = {
        "selected_task_id": selected["task_id"],
        "independent_scene": fresh["scene_id"],
        "selection": "Recorded agent dimensions; 5 cm mapping, 30 cm compact support regions and ordered side/down stair observations. Frozen before S9 graph scores.",
        "agents": agents,
    }
    path = ROOT / "final_recipe.json"
    if path.exists():
        assert json.loads(path.read_text()) == recipe

    path.write_text(json.dumps(recipe, indent=2) + "\n")
    original_yaml = ROOT / "recommended-places.yaml"
    archive = ROOT / "initial-places.yaml"
    if not archive.exists():
        archive.write_text(original_yaml.read_text())

    exported = copy.deepcopy(selected["hydra"])
    exported["frontend"]["traversability_places"].pop("sinks")
    exported["paths"] = [
        name for name in exported["paths"] if "hydra_stair_audit" not in name
    ]
    original_yaml.write_text(
        "# MP3D recorded-agent profile; HM3D clearance_m is 1.2 m.\n# Additional stair views are recorded separately in each task trajectory.\n"
        + yaml.safe_dump({"hydra": exported}, sort_keys=False)
    )
    parents = [tasks[index] for index in (14, 15, 19)]
    fresh_parent = copy.deepcopy(selected)
    fresh_parent["scene"] = fresh
    _sweep(fresh_parent)
    parents.append(fresh_parent)
    learned = copy.deepcopy(fresh_parent)
    learned["semantics"] = copy.deepcopy(tasks[18]["semantics"])
    parents.append(learned)
    ids = [selected["task_id"]]
    for parent in parents:
        task = copy.deepcopy(selected)
        for key in ("scene", "semantics", "evaluation"):
            task[key] = copy.deepcopy(parent[key])

        scene = task["scene"]["scene_id"]
        agent = agents[scene]
        variant = "final-agent-" + task["semantics"]["type"]
        places = task["hydra"]["frontend"]["traversability_places"]
        places["estimator"].update(
            clearance_m=agent["agent_height"],
            clearance_radius_m=agent["agent_radius"],
            clearance_start_m=agent["agent_max_climb"],
        )
        places["clustering"]["max_step_m"] = agent["agent_max_climb"]
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (scene + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="final-transfer",
            navigation_agent=agent,
            parent_task_id=parent["task_id"],
            split="validation" if scene == fresh["scene_id"] else "tuning-replay",
            expected_frames=len(task["scene"]["options"]["resolved_trajectory"]),
        )
        if "stair_sweep" in parent["provenance"]:
            task["provenance"]["stair_sweep"] = parent["provenance"]["stair_sweep"]

        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

        ids.append(task["task_id"])

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    (ROOT / "final_selection.json").write_text(
        json.dumps({"task_ids": ids, "recipe": "final_recipe.json"}, indent=2) + "\n"
    )
    print("TOTAL", len(tasks), "SELECTED", ids)


if __name__ == "__main__":
    main()
