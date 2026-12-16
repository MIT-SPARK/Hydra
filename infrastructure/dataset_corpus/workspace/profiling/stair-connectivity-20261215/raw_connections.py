"""Separate graph topology from strict straight-segment support checks."""

import json
from pathlib import Path

import numpy as np
from hydra_python.datasets.artifacts import load_result
from mesh_support import _connection_scores, _scene_geometry
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent


def main():
    """Report unfiltered floor connectivity using identical floor associations."""
    geometry = {}
    rows = []
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    selected = set(json.loads((ROOT / "final_selection.json").read_text())["task_ids"])
    for task in tasks:
        directory = ROOT / "results" / task["task_id"]
        if (
            task["task_id"] not in selected
            or not (directory / "study_metrics.json").exists()
        ):
            continue

        output = ROOT / "analysis" / (task["task_id"] + ".raw_connections.json")
        if output.exists():
            row = json.loads(output.read_text())
        else:
            nav, _, _, reference, _, physical, valid, floors, known = _scene_geometry(
                task, geometry
            )
            graph = load_result(directory)
            observed = (
                cKDTree(np.load(directory / "observed_surfaces.npy")).query(reference)[
                    0
                ]
                <= 0.2
            )
            scores = _connection_scores(
                graph,
                nav,
                reference,
                physical,
                valid,
                floors,
                known,
                observed,
                [True for _ in graph.get_layer("PLACES").edges],
            )
            row = {
                "task_id": task["task_id"],
                "scene": task["scene"]["scene_id"],
                "variant": task["provenance"]["variant"],
                "definition": "Unfiltered graph edges with the same scene-projected floor associations as mesh_support.py. This measures topology only and does not establish collision-free motion.",
                "floor_connections": scores,
            }
            output.write_text(json.dumps(row, indent=2) + "\n")

        rows.append(row)
        print(row["scene"], row["variant"], row["floor_connections"], flush=True)

    (ROOT / "raw_connections.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
