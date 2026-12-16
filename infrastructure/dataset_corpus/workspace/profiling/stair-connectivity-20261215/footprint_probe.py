"""Probe encoding losses using audited cells, without changing generated graphs."""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from evaluate import _floor_levels, _floor_points
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.geometry import assign_places
from hydra_python.evaluation.mp3d import graph_places


def _radial_cells(cells, center, count, resolution):
    start = tuple(np.round(center[:2] / resolution - 0.5).astype(int))
    radii = []
    for angle in np.arange(count) * 2 * np.pi / count:
        direction = np.array([np.cos(angle), np.sin(angle)])
        direction[np.abs(direction) < 1e-10] = 0
        delta = np.divide(
            resolution, np.abs(direction), out=np.full(2, np.inf), where=direction != 0
        )
        distances = delta / 2
        index = np.array(start)
        while tuple(index) in cells:
            distance = distances.min()
            crossing = distances <= distance + 1e-10
            index[crossing] += np.sign(direction[crossing]).astype(int)
            distances[crossing] += delta[crossing]

        radii.append(distance)

    return radii


def main():
    """Compare current encoding to supported-cell ray boundaries as a diagnosis."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    areas = {
        row["scene"]: row["stair_areas"]
        for row in json.loads(
            (ROOT.parent / "graph-followup-20261215/stair_comparison.json").read_text()
        )
    }
    summaries = []
    for task in tasks:
        if task["provenance"]["variant"] != "baseline-audit":
            continue

        name = task["scene"]["scene_id"]
        graph = load_result(ROOT / "results" / task["task_id"])
        reference = _floor_points(task)
        levels = _floor_levels(task, reference)
        assigned = assign_places(reference, graph_places(graph))
        surfaces = np.loadtxt(
            ROOT / "surfaces" / (name + "-baseline.csv"), skiprows=1, delimiter=","
        )
        groups = {}
        for row in surfaces[(surfaces[:, 3] == 1) & (surfaces[:, 7] >= 0)]:
            groups.setdefault(int(row[7]), []).append(row[:3])

        resolution = task["hydra"]["active_window"]["volumetric_map"]["voxel_size"]
        changed = 0
        for node in graph.get_layer("PLACES").nodes:
            points = groups.get(node.id.value & ((1 << 56) - 1))
            if not points:
                continue

            points = np.array(points)
            index = np.argmin(np.linalg.norm(points - node.attributes.position, axis=1))
            center = points[index]
            cells = {
                tuple(p) for p in np.round(points[:, :2] / resolution - 0.5).astype(int)
            }
            radii = _radial_cells(cells, center, len(node.attributes.radii), resolution)
            node.attributes.position = center
            node.attributes.radii = radii
            node.attributes.min_radius = min(radii)
            node.attributes.max_radius = max(radii)
            changed += 1

        encoded = assign_places(reference, graph_places(graph))
        rows = []
        for area in areas[name]:
            mask = (
                np.linalg.norm(reference[:, :2] - area["center_xy"], axis=1)
                <= area["radius_m"]
            ) & (np.abs(reference[:, 2, None] - np.array(levels)).min(axis=1) > 0.25)
            rows.append(
                {
                    "original": float((assigned[mask] != 0).mean()),
                    "ray_encoded_audit_cells": float((encoded[mask] != 0).mean()),
                }
            )

        summary = {
            "scene": name,
            "modified_nodes": changed,
            "diagnostic_only": True,
            "stair_areas": rows,
        }
        summaries.append(summary)
        print(summary, flush=True)

    (ROOT / "footprint_probe.json").write_text(json.dumps(summaries, indent=2) + "\n")


if __name__ == "__main__":
    main()
