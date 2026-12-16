"""Append surface-state audits without changing reconstruction settings."""

import copy
import json
import subprocess
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Instrument the original fine-resolution tuning runs with an output sink."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    sources = {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ("hydra", "khronos", "spark_dsg", "semantic_inference")
    }
    originals = [
        json.loads(line)
        for line in (ROOT.parent / "graph-followup-20261215/tasks.jsonl")
        .read_text()
        .splitlines()
    ]
    (ROOT / "surfaces").mkdir(exist_ok=True)
    for original in originals:
        if (
            not original["provenance"]["variant"].endswith("stairs-v0.05")
            or original["provenance"]["split"] != "tuning"
        ):
            continue

        task = copy.deepcopy(original)
        scene = task["scene"]["scene_id"]
        task["hydra"]["paths"].append(
            "/home/ubuntu/colcon_ws/install/hydra_stair_audit/lib/libhydra_stair_audit.so"
        )
        task["hydra"]["frontend"]["traversability_places"]["sinks"] = [
            {
                "type": "StairAudit",
                "path": str(ROOT / "surfaces" / (scene + "-baseline.csv")),
            }
        ]
        task["provenance"].update(
            variant="baseline-audit",
            sources=sources,
            parent_task_id=original["task_id"],
            experiment="stair-connectivity",
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
