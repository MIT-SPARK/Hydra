"""Test upright learned inference with fixed fusion inputs and references."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id
from model_vocabulary import object_vocabulary


def main():
    """Append comparisons selected by the mask-quality diagnostic."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "bbox-association"
    )
    variants = [
        ("upright-half", False, False, "legacy"),
        ("upright-native", True, False, "legacy"),
        ("upright-concrete", True, True, "legacy"),
        ("upright-confidence", True, True, "confidence"),
        ("upright-small", True, True, "small"),
    ]
    for name, native, concrete, policy in variants:
        if any(task["provenance"]["variant"] == name for task in tasks):
            continue

        task = copy.deepcopy(original)
        names, ids = object_vocabulary(task, concrete)
        task["semantics"]["model"]["text_prompt"] = names
        task["semantics"]["label_ids"] = ids
        task["semantics"]["preprocessing"] = {
            "upright": True,
            "native_resolution": native,
            "overlap": policy,
        }
        task["provenance"]["variant"] = name
        task["hydra"]["active_window"]["track_logger"]["log_path"] = str(
            ROOT / "tracks" / name
        )
        task["task_id"] = task_id(task)
        tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
