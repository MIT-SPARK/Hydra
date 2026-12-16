"""Freeze stair configuration comparisons against the existing pilot routes."""

import copy
import json
import subprocess
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent / "graph-followup-20261215"


def main():
    """Plan separate estimation and place geometry comparisons on two scenes."""
    sources = {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ("hydra", "khronos", "spark_dsg", "semantic_inference")
    }
    originals = [
        json.loads(line) for line in (OLD / "tasks.jsonl").read_text().splitlines()
    ]
    tasks = []
    for variant in ("small-places", "clearance-evidence", "combined"):
        for original in originals:
            if (
                not original["provenance"]["variant"].endswith("stairs-v0.05")
                or original["provenance"]["split"] != "tuning"
            ):
                continue

            task = copy.deepcopy(original)
            places = task["hydra"]["frontend"]["traversability_places"]
            if variant in ("small-places", "combined"):
                places["clustering"].update(max_radius=0.4, max_height_variation_m=0.1)

            if variant in ("clearance-evidence", "combined"):
                places["estimator"]["min_clearance_fraction"] = 0.25

            task["provenance"].update(
                variant=variant,
                sources=sources,
                parent_task_id=original["task_id"],
                experiment="stair-connectivity",
            )
            task["task_id"] = task_id(task)
            tasks.append(task)

    for name in ("results", "logs", "scratch"):
        (ROOT / name).mkdir(exist_ok=True)

    path = ROOT / "tasks.jsonl"
    if path.exists():
        assert [json.loads(line) for line in path.read_text().splitlines()] == tasks

    path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("PLANNED", len(tasks))


if __name__ == "__main__":
    main()
