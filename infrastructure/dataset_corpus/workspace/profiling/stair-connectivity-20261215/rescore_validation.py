"""Repair an evaluation-only reference while preserving generated artifacts."""

import copy
import hashlib
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from evaluate import evaluate
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import task_id


def main():
    """Rescore the HM3D graph with its required scene-info region reference."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "heldout-hm3d"
    )
    task = copy.deepcopy(original)
    task["evaluation"]["regions"] = {
        "reference": str(
            ROOT.parent
            / "graph-tuning-20261214"
            / (task["scene"]["scene_id"] + ".scene_info.json")
        )
    }
    task["provenance"].update(
        variant="heldout-hm3d-scored",
        reused_generation_task_id=original["task_id"],
        evaluation_correction="Add required HM3D region reference; generation inputs and floor/object observations are unchanged",
    )
    task["task_id"] = task_id(task)
    for key in original.keys() - {"evaluation", "provenance", "task_id"}:
        assert task[key] == original[key]

    assert {
        key: value for key, value in task["evaluation"].items() if key != "regions"
    } == original["evaluation"]
    if not any(previous["task_id"] == task["task_id"] for previous in tasks):
        tasks.append(task)
        manifest.write_text("".join(json.dumps(item) + "\n" for item in tasks))

    source = ROOT / "results" / original["task_id"]
    validate_result(source)
    destination = ROOT / "results" / task["task_id"]
    if not destination.exists():
        shutil.copytree(source, destination)
        (destination / "task.json").write_text(json.dumps(task, indent=2) + "\n")
        result = json.loads((destination / "result.json").read_text())
        result.update(task_id=task["task_id"], generation_task_id=original["task_id"])
        (destination / "result.json").write_text(json.dumps(result, indent=2) + "\n")

    source_hash = hashlib.sha256(
        (source / "backend/dsg.sparkdsg").read_bytes()
    ).hexdigest()
    assert (
        hashlib.sha256((destination / "backend/dsg.sparkdsg").read_bytes()).hexdigest()
        == source_hash
    )
    validate_result(destination)
    (destination / "generation_reuse.json").write_text(
        json.dumps(
            {
                "source_task_id": original["task_id"],
                "backend_graph_sha256": source_hash,
                "allowed_difference": "evaluation.regions, provenance, task_id",
                "native_inputs_unchanged": True,
            },
            indent=2,
        )
        + "\n"
    )
    summary = evaluate(destination)
    (ROOT / "superseded_tasks.json").write_text(
        json.dumps({original["task_id"]: task["task_id"]}, indent=2) + "\n"
    )
    print("RESCORED", task["task_id"], summary["places"], flush=True)


if __name__ == "__main__":
    main()
