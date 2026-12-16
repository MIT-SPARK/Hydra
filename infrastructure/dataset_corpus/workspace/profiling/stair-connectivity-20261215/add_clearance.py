"""Test body clearance and steep diagonal shortcuts found on a failed path."""

import copy
import json
import subprocess
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Append independent slope and clearance diagnostics on the new scene."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "heldout-mp3d"
    )
    source = subprocess.check_output(
        ["git", "-C", "src/hydra", "rev-parse", "HEAD"], text=True
    ).strip()
    for variant, slope, radius in (
        ("slope-only", 1.0, 0.0),
        ("clearance-only", 3.0, 0.1),
        ("body-clearance", 1.0, 0.1),
        ("body-clearance-wide", 1.0, 0.15),
    ):
        task = copy.deepcopy(original)
        places = task["hydra"]["frontend"]["traversability_places"]
        places["clustering"]["max_slope"] = slope
        places["estimator"]["clearance_radius_m"] = radius
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="connection-debug",
            split="tuning",
            parent_task_id=original["task_id"],
            diagnosis="Original shortest path uses non-navigable margins and a 41 cm diagonal rise; this scene is now exploratory rather than independent validation",
        )
        task["provenance"]["sources"]["hydra"] = source
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
