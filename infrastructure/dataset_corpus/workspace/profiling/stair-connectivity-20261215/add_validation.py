"""Freeze a stair recipe before scoring separate scene groups."""

import copy
import json
from pathlib import Path

import yaml
from add_compact import _sweep
from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Apply compact supports and the fixed observation recipe to held-out scenes."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    selected = next(
        task for task in tasks if task["provenance"]["variant"] == "stair-sweep"
    )
    recipe = {
        "selected_task_id": selected["task_id"],
        "native_sources": selected["provenance"]["sources"],
        "selection": "Compact support bands and supplemental side/down stair views, frozen before held-out graph scores",
        "validation_scene_ids": [
            "00862-LT9Jq6dN3Ea",
            json.loads((ROOT / "transfer_route.json").read_text())["scene"]["scene_id"],
        ],
    }
    path = ROOT / "frozen_recipe.json"
    if path.exists():
        assert json.loads(path.read_text()) == recipe

    path.write_text(json.dumps(recipe, indent=2) + "\n")
    exported = copy.deepcopy(selected["hydra"])
    exported["frontend"]["traversability_places"].pop("sinks")
    exported["paths"] = [
        name for name in exported["paths"] if "hydra_stair_audit" not in name
    ]
    (ROOT / "recommended-places.yaml").write_text(
        "# Geometry settings; Habitat stair views are a separate observation recipe.\n"
        + yaml.safe_dump({"hydra": exported}, sort_keys=False)
    )
    old = [
        json.loads(line)
        for line in (ROOT.parent / "graph-followup-20261215/tasks.jsonl")
        .read_text()
        .splitlines()
    ]
    validation = next(
        task
        for task in old
        if task["scene"]["scene_id"] == "00862-LT9Jq6dN3Ea"
        and task["provenance"]["variant"].endswith("stairs-v0.05")
    )
    configurations = [
        ("heldout-hm3d", validation["scene"], selected["semantics"]),
        (
            "heldout-mp3d",
            json.loads((ROOT / "transfer_route.json").read_text())["scene"],
            selected["semantics"],
        ),
    ]
    learned = next(
        json.loads(line)
        for line in (ROOT.parent / "graph-tuning-20261214/final-tasks.jsonl")
        .read_text()
        .splitlines()
        if json.loads(line)["scene"]["dataset"] == "mp3d"
        and json.loads(line)["semantics"]["type"] == "yoloe"
    )
    configurations.append(
        ("heldout-mp3d-learned", configurations[1][1], learned["semantics"])
    )
    for name, scene, semantics in configurations:
        task = copy.deepcopy(selected)
        task["scene"] = copy.deepcopy(scene)
        task["semantics"] = copy.deepcopy(semantics)
        task["provenance"].update(
            variant=name,
            phase="frozen-transfer",
            split="validation",
            role=name,
            parent_task_id=selected["task_id"],
        )
        _sweep(task)
        task["hydra"]["frontend"]["traversability_places"]["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + name + ".csv")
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
                task["provenance"]["variant"],
                len(task["scene"]["options"]["resolved_trajectory"]),
            )
            for task in tasks[-3:]
        ],
    )


if __name__ == "__main__":
    main()
