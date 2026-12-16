"""Bounded contact-area sensitivity check alongside strict center-ray metrics."""

import json
import sys
from pathlib import Path

import click
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))

from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.geometry import navmesh_support
from mesh_support import _connection_scores, _physical_hits, _scene_geometry


def _supported_points(mesh, vertices, faces, points, margin):
    offsets = [np.zeros(3)]
    if margin:
        for angle in np.arange(8) * np.pi / 4:
            offsets.append(
                np.array([margin * np.cos(angle), margin * np.sin(angle), 0])
            )

    shifted = (points[None, :, :] + np.array(offsets)[:, None, :]).reshape(-1, 3)
    _, physical = _physical_hits(mesh, shifted, 0.2)
    navigable = navmesh_support(shifted, vertices, faces, height_tolerance=0.4)
    return (physical & navigable).reshape(len(offsets), len(points)).any(axis=0)


@click.command()
@click.argument("indices", nargs=-1, type=int)
def main(indices):
    """Check a fixed 5 cm contact radius without replacing strict scores."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    geometry = {}
    for index in indices:
        task = tasks[index]
        output = ROOT / "analysis" / (task["task_id"] + ".contact_support.json")
        if output.exists():
            print(json.loads(output.read_text()), flush=True)
            continue

        nav, vertices, faces, reference, mesh, physical, valid, floors, known = (
            _scene_geometry(task, geometry)
        )
        directory = ROOT / "results" / task["task_id"]
        graph = load_result(directory)
        segments = []
        for edge in graph.get_layer("PLACES").edges:
            first = graph.get_node(edge.source).attributes.position
            second = graph.get_node(edge.target).attributes.position
            segments.append(
                np.linspace(
                    first,
                    second,
                    max(2, int(np.ceil(np.linalg.norm(second - first) / 0.1)) + 1),
                )
            )

        points = np.vstack(segments)
        supported = _supported_points(mesh, vertices, faces, points, 0.05)
        offsets = np.cumsum([len(segment) for segment in segments])[:-1]
        edges = [part.all() for part in np.split(supported, offsets)]
        observed = (
            cKDTree(np.load(directory / "observed_surfaces.npy")).query(reference)[0]
            <= 0.2
        )
        scores = _connection_scores(
            graph, nav, reference, physical, valid, floors, known, observed, edges
        )
        result = {
            "task_id": task["task_id"],
            "scene": task["scene"]["scene_id"],
            "variant": task["provenance"]["variant"],
            "contact_radius_m": 0.05,
            "definition": "For each <=10 cm edge sample, the center or one of eight points on a 5 cm horizontal ring must jointly have upward original-mesh support within 20 cm vertically and navigation eligibility within 40 cm vertically. This bounds sensitivity to cell-boundary offsets and small scan holes; original zero-radius checks are retained. It does not permit 20 cm horizontal gaps.",
            "floor_connections": scores,
            "unsupported_edge_fraction": float(1 - np.mean(edges)),
        }
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(result, flush=True)


if __name__ == "__main__":
    main()
