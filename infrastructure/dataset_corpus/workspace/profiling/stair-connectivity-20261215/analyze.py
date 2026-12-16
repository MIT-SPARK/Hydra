"""Measure stair coverage, physical edge support and remaining graph gaps."""

import json
import sys
from pathlib import Path

import networkx as nx
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
OLD = ROOT.parent / "graph-followup-20261215"
sys.path.insert(0, str(PILOT))

from evaluate import _floor_levels, _floor_points
from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import assign_places, navmesh_support
from hydra_python.evaluation.mp3d import (
    _floor_connections,
    _graph_edge_support,
    graph_places,
)


def _inspect(directory, task, areas):
    import habitat_sim

    scene = task["scene"]["scene_id"]
    nav = habitat_sim.PathFinder()
    assert nav.load_nav_mesh(str(PILOT / (scene + ".navmesh")))
    vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
    faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
    reference = _floor_points(task)
    levels = _floor_levels(task, reference)
    graph = load_result(directory)
    nodes = list(graph.get_layer("PLACES").nodes)
    positions = np.array([node.attributes.position for node in nodes])
    ids = [node.id.value for node in nodes]
    valid_nodes = navmesh_support(positions, vertices, faces)
    edges = list(graph.get_layer("PLACES").edges)
    supported = np.asarray(_graph_edge_support(graph, vertices, faces))
    valid_by_id = dict(zip(ids, valid_nodes))
    observed = (
        cKDTree(np.load(directory / "observed_surfaces.npy")).query(reference)[0] <= 0.2
    )
    distances = np.abs(reference[:, 2, None] - np.array(levels)[None, :])
    connections = _floor_connections(
        graph,
        nav,
        reference,
        distances.argmin(axis=1),
        distances.min(axis=1) <= 0.75,
        observed,
        supported,
    )
    study = json.loads((directory / "study_metrics.json").read_text())
    if task["scene"]["dataset"] == "mp3d":
        connections = study["places"]["physical_floor_connectivity"]

    invalid_endpoints = np.array(
        [not (valid_by_id[edge.source] and valid_by_id[edge.target]) for edge in edges]
    )
    physical = nx.Graph()
    physical.add_nodes_from(ids)
    physical.add_edges_from(
        (edge.source, edge.target) for edge, valid in zip(edges, supported) if valid
    )
    components = list(nx.connected_components(physical))
    components.sort(key=len, reverse=True)
    local = []
    assignments = assign_places(reference, graph_places(graph), height_tolerance=0.2)
    for area in areas:
        mask = (
            np.linalg.norm(reference[:, :2] - area["center_xy"], axis=1)
            <= area["radius_m"]
        ) & (distances.min(axis=1) > 0.25)
        seen = mask & observed
        local.append(
            {
                "samples": int(mask.sum()),
                "observed_samples": int(seen.sum()),
                "coverage": float((assignments[mask] != 0).mean())
                if mask.any()
                else None,
                "observed_coverage": float((assignments[seen] != 0).mean())
                if seen.any()
                else None,
            }
        )

    return {
        "scene": scene,
        "variant": task["provenance"]["variant"],
        "task_id": task["task_id"],
        "directory": str(directory),
        "places": len(nodes),
        "edges": len(edges),
        "unsupported_edge_fraction": float((~supported).mean()),
        "unsupported_node_fraction": float((~valid_nodes).mean()),
        "unsupported_edges_with_invalid_endpoint": int(
            (~supported & invalid_endpoints).sum()
        ),
        "unsupported_edges_between_valid_endpoints": int(
            (~supported & ~invalid_endpoints).sum()
        ),
        "supported_components": len(components),
        "largest_supported_component_nodes": len(components[0]) if components else 0,
        "floor_connections": connections,
        "stair_areas": local,
        "floor_coverage": study["places"]["reference_coverage"],
        "footprint_precision": study["places"]["footprint_precision"],
    }


def main():
    """Compare completed experiments to immutable previous reconstruction controls."""
    comparison = json.loads((OLD / "stair_comparison.json").read_text())
    areas = {row["scene"]: row["stair_areas"] for row in comparison}
    rows = []
    for group in (OLD, ROOT):
        for line in (group / "tasks.jsonl").read_text().splitlines():
            task = json.loads(line)
            if group == OLD and not task["provenance"]["variant"].endswith(
                "stairs-v0.05"
            ):
                continue

            directory = group / "results" / task["task_id"]
            if not (directory / "study_metrics.json").exists():
                continue

            output = ROOT / "analysis" / (task["task_id"] + ".json")
            if output.exists():
                row = json.loads(output.read_text())
            else:
                scene = task["scene"]["scene_id"]
                if scene not in areas:
                    poses = np.array(task["scene"]["options"]["resolved_trajectory"])
                    positions = poses[:, :3, 3] @ WORLD_T_HABITAT[:3, :3].T
                    changing = np.r_[False, np.abs(np.diff(positions[:, 2])) > 0.03]
                    route = positions[changing, :2]
                    center = route.mean(axis=0)
                    areas[scene] = [
                        {
                            "center_xy": center.tolist(),
                            "radius_m": float(
                                np.linalg.norm(route - center, axis=1).max() + 1.0
                            ),
                        }
                    ]

                row = _inspect(directory, task, areas[task["scene"]["scene_id"]])
                output.parent.mkdir(exist_ok=True)
                output.write_text(json.dumps(row, indent=2) + "\n")

            rows.append(row)
            print(
                row["scene"],
                row["variant"],
                "stairs",
                [
                    round(a["coverage"], 3) if a["coverage"] is not None else None
                    for a in row["stair_areas"]
                ],
                "connections",
                row["floor_connections"],
                "unsupported",
                round(row["unsupported_edge_fraction"], 3),
                flush=True,
            )

    (ROOT / "analysis.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
