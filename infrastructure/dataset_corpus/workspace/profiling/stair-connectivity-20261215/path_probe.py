"""Trace concrete stair-route failures through the generated place graph."""

import json
import sys
from pathlib import Path

import habitat_sim
import networkx as nx
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))
from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import navmesh_support
from mesh_probe import _world_mesh
from mesh_support import _physical_hits


def main():
    """Inspect unsupported samples on the raw shortest path between landings."""
    index = int(sys.argv[1]) if len(sys.argv) > 1 else 17
    task = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ][index]
    graph = load_result(ROOT / "results" / task["task_id"])
    nodes = list(graph.get_layer("PLACES").nodes)
    positions = np.array([node.attributes.position for node in nodes])
    ids = [node.id.value for node in nodes]
    mesh = _world_mesh(task)
    nav = habitat_sim.PathFinder()
    assert nav.load_nav_mesh(str(PILOT / (task["scene"]["scene_id"] + ".navmesh")))
    vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
    faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
    poses = np.array(task["scene"]["options"]["resolved_trajectory"])
    route = poses[:, :3, 3] @ WORLD_T_HABITAT[:3, :3].T - [0, 0, 1.5]
    anchors, valid = _physical_hits(mesh, route[[0, np.argmax(route[:, 2])]], 0.4)
    distances, selected = cKDTree(positions).query(anchors)
    topology = nx.Graph()
    for edge in graph.get_layer("PLACES").edges:
        first = graph.get_node(edge.source).attributes.position
        second = graph.get_node(edge.target).attributes.position
        topology.add_edge(
            edge.source, edge.target, weight=float(np.linalg.norm(second - first))
        )

    path = nx.shortest_path(
        topology, ids[selected[0]], ids[selected[1]], weight="weight"
    )
    failures = []
    path_positions = []
    for first, second in zip(path[:-1], path[1:]):
        endpoints = np.array(
            [
                graph.get_node(first).attributes.position,
                graph.get_node(second).attributes.position,
            ]
        )
        path_positions.append(endpoints)
        points = np.linspace(
            *endpoints,
            max(2, int(np.ceil(np.linalg.norm(endpoints[1] - endpoints[0]) / 0.1)) + 1),
        )
        physical, hit = _physical_hits(mesh, points, 0.5)
        errors = np.abs(physical[:, 2] - points[:, 2])
        supported = hit & (errors <= 0.2)
        navigable = navmesh_support(points, vertices, faces, height_tolerance=0.4)
        if not (supported & navigable).all():
            failures.append(
                {
                    "node_ids": [int(first), int(second)],
                    "endpoints": endpoints.tolist(),
                    "point_heights": points[:, 2].tolist(),
                    "physical_heights": physical[:, 2].tolist(),
                    "hit_within_50cm": hit.tolist(),
                    "physical_support": supported.tolist(),
                    "navigation_eligibility": navigable.tolist(),
                }
            )

    summary = {
        "task_id": task["task_id"],
        "variant": task["provenance"]["variant"],
        "anchor_projection_valid": valid.tolist(),
        "anchor_node_distances": distances.tolist(),
        "path_nodes": len(path),
        "failed_segments": failures,
    }
    (ROOT / (task["task_id"] + ".path_probe.json")).write_text(
        json.dumps(summary, indent=2) + "\n"
    )
    np.savez_compressed(
        ROOT / (task["task_id"] + ".path_probe.npz"),
        segments=path_positions,
        anchors=anchors,
        route=route,
    )
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    main()
