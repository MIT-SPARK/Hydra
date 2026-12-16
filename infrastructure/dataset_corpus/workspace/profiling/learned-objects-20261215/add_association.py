"""Test association precision against observed neighboring-instance confusion."""

import copy
import json
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Append controlled association comparisons without revising prior tasks."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    originals = [
        task
        for task in tasks
        if task["provenance"]["variant"].endswith("-larger-model")
    ]
    for original in originals:
        for threshold in (0.15, 0.3):
            task = copy.deepcopy(original)
            name = original["provenance"]["role"] + "-association-" + str(threshold)
            task["hydra"]["active_window"]["tracker"]["min_semantic_iou"] = threshold
            task["hydra"]["active_window"]["track_logger"]["log_path"] = str(
                ROOT / "tracks" / name
            )
            task["provenance"].update(variant=name, split="association-debug")
            task["task_id"] = task_id(task)
            if not any(previous["task_id"] == task["task_id"] for previous in tasks):
                tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks))


if __name__ == "__main__":
    main()
