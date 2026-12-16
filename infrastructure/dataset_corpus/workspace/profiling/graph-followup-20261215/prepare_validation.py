"""Check training-selected changes on the original validation scenes."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))

from hydra_python.datasets.tasks import task_id


def main():
    """Freeze only changed learned presets, selected using tuning scenes alone."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    training = [
        task
        for task in tasks
        if task["provenance"]["split"] == "tuning"
        and task["semantics"]["type"] == "yoloe"
    ]
    scored = []
    for task in training:
        path = ROOT / "results" / task["task_id"] / "study_metrics.json"
        if not path.exists():
            raise RuntimeError(
                "Complete every training comparison before selecting validation settings"
            )

        score = json.loads(path.read_text())["objects"]["aabb"]["0.25"]["visible"]["f1"]
        scored.append((score, task))

    originals = [
        json.loads(line)
        for line in (PILOT / "final-tasks.jsonl").read_text().splitlines()
    ]
    validation = []
    selection = []
    for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
        subset = [
            (score, task)
            for score, task in scored
            if task["scene"]["dataset"] == dataset
        ]
        score, chosen = max(subset, key=lambda row: row[0])
        control_score, control = next(
            row
            for row in subset
            if row[1]["provenance"]["variant"] == "objects-c0.25-n5"
        )
        entry = {
            "dataset": dataset,
            "tuning_baseline_f1": control_score,
            "tuning_selected_f1": score,
            "selected_variant": chosen["provenance"]["variant"],
            "tuning_task_id": chosen["task_id"],
        }
        if chosen["task_id"] != control["task_id"]:
            original = next(
                task
                for task in originals
                if task["scene"]["dataset"] == dataset
                and task["provenance"]["split"] == "validation"
                and task["semantics"]["type"] == "yoloe"
            )
            task = copy.deepcopy(original)
            task["semantics"]["model"]["confidence_threshold"] = chosen["semantics"][
                "model"
            ]["confidence_threshold"]
            for field in ("min_num_observations", "min_voxel_hits"):
                task["hydra"]["active_window"]["tracker"][field] = chosen["hydra"][
                    "active_window"
                ]["tracker"][field]

            task["provenance"].update(
                sources=chosen["provenance"]["sources"],
                variant="validation-" + chosen["provenance"]["variant"],
                experiment="validation",
                parent_task_id=original["task_id"],
                selected_by_training_task_id=chosen["task_id"],
            )
            task["task_id"] = task_id(task)
            entry["validation_task_id"] = task["task_id"]
            validation.append(task)

        selection.append(entry)

    original = next(
        task
        for task in originals
        if task["scene"]["dataset"] == "hm3d"
        and task["provenance"]["split"] == "validation"
        and task["semantics"]["type"] == "annotations"
    )
    task = copy.deepcopy(original)
    task["hydra"]["active_window"]["volumetric_map"]["voxel_size"] = 0.05
    task["provenance"].update(
        sources=training[0]["provenance"]["sources"],
        variant="validation-stairs-v0.05",
        experiment="validation_stairs",
        parent_task_id=original["task_id"],
    )
    task["task_id"] = task_id(task)
    validation.append(task)

    existing = [
        task
        for task in tasks
        if task["provenance"].get("experiment") in ("validation", "validation_stairs")
    ]
    if existing and existing != validation:
        raise RuntimeError("Selection would alter frozen validation tasks")

    if not existing:
        with (ROOT / "tasks.jsonl").open("a") as stream:
            stream.write("".join(json.dumps(task) + "\n" for task in validation))

    (ROOT / "validation-tasks.jsonl").write_text(
        "".join(json.dumps(task) + "\n" for task in validation)
    )
    (ROOT / "selection.json").write_text(json.dumps(selection, indent=2))
    print(json.dumps(selection, indent=2), flush=True)


if __name__ == "__main__":
    main()
