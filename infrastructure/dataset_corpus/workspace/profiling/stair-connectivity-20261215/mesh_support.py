"""Check scene-mesh support while retaining the original navigation metrics."""

import itertools
import json
import sys
from pathlib import Path

import habitat_sim
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
OLD = ROOT.parent / "graph-followup-20261215"
sys.path.insert(0, str(PILOT))

from evaluate import _floor_levels, _floor_points
from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import connectivity_scores, navmesh_support
from hydra_python.evaluation.mp3d import _room_reference
from mesh_probe import _world_mesh
from spark_dsg.mp3d import load_mp3d_info


def _physical_hits(mesh, points, tolerance):
    hits, rays, triangles = mesh.ray.intersects_location(
        points + [0, 0, tolerance], np.tile([0, 0, -1], (len(points), 1))
    )
    if not len(hits):
        return points.copy(), np.zeros(len(points), dtype=bool)

    distances = np.abs(hits[:, 2] - points[rays, 2])
    allowed = (distances <= tolerance + 1e-8) & (mesh.face_normals[triangles, 2] >= 0.5)
    best = np.full(len(points), np.inf)
    projected = points.copy()
    for hit, ray, distance in zip(hits[allowed], rays[allowed], distances[allowed]):
        if distance < best[ray]:
            best[ray] = distance
            projected[ray] = hit

    return projected, np.isfinite(best)


def _connection_scores(
    graph, nav, reference, physical, valid, floors, known, observed, supported
):
    habitat_points = reference @ WORLD_T_HABITAT[:3, :3]
    islands = np.array([nav.get_island(p.astype(np.float32)) for p in habitat_points])
    retained = np.flatnonzero(valid)
    tree = cKDTree(physical[valid])
    node_levels = {}
    for node in graph.get_layer("PLACES").nodes:
        distance, local = tree.query(node.attributes.position)
        index = retained[local]
        node_levels[node.id.value] = (
            (int(islands[index]), int(floors[index]))
            if distance <= 0.3 and known[index]
            else None
        )

    edges = [
        (edge.source, edge.target)
        for edge, allowed in zip(graph.get_layer("PLACES").edges, supported)
        if allowed
    ]
    scores = {}
    for prefix, mask in (("", known), ("observed_", known & observed)):
        expected = {
            (int(island), int(first), int(second))
            for island in np.unique(islands)
            for first, second in itertools.combinations(
                np.unique(floors[(islands == island) & mask]), 2
            )
        }
        scores.update(
            {
                prefix + key: value
                for key, value in connectivity_scores(
                    node_levels, edges, expected
                ).items()
            }
        )

    return scores


def _scene_geometry(task, geometry):
    scene = task["scene"]["scene_id"]
    if scene not in geometry:
        nav = habitat_sim.PathFinder()
        assert nav.load_nav_mesh(str(PILOT / (scene + ".navmesh")))
        vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
        faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
        reference = _floor_points(task)
        mesh = _world_mesh(task)
        physical, valid = _physical_hits(mesh, reference, 0.4)
        if task["scene"]["dataset"] == "mp3d":
            info = load_mp3d_info(Path(task["scene"]["path"]) / (scene + ".house"))
            rooms = _room_reference(reference, info)
            lookup = {row["region_index"] + 1: row["level_index"] for row in info["R"]}
            floors = np.array([lookup.get(int(room), 0) for room in rooms])
            known = rooms != 0
        else:
            distance = np.abs(
                reference[:, 2, None] - np.array(_floor_levels(task, reference))
            )
            floors = distance.argmin(axis=1)
            known = distance.min(axis=1) <= 0.75

        geometry[scene] = (
            nav,
            vertices,
            faces,
            reference,
            mesh,
            physical,
            valid,
            floors,
            known,
        )

    return geometry[scene]


def _inspect(directory, task, geometry):
    scene = task["scene"]["scene_id"]
    nav, vertices, faces, reference, mesh, physical, valid, floors, known = (
        _scene_geometry(task, geometry)
    )
    graph = load_result(directory)
    edges = list(graph.get_layer("PLACES").edges)
    segments = []
    for edge in edges:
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
    _, supported = _physical_hits(mesh, points, 0.2)
    supported &= navmesh_support(points, vertices, faces, height_tolerance=0.4)
    offsets = np.cumsum([len(segment) for segment in segments])[:-1]
    supported_edges = [part.all() for part in np.split(supported, offsets)]
    observed = (
        cKDTree(np.load(directory / "observed_surfaces.npy")).query(reference)[0] <= 0.2
    )
    connections = _connection_scores(
        graph, nav, reference, physical, valid, floors, known, observed, supported_edges
    )
    return {
        "scene": scene,
        "variant": task["provenance"]["variant"],
        "task_id": task["task_id"],
        "definition": "Every segment sample (<=10 cm spacing) has upward-facing original scene-mesh support within 20 cm vertically AND navigation eligibility within 40 cm vertically. Floor labels/islands retain original reference points; node-level association uses their mesh projections (<=40 cm). This is a separate diagnostic; original 20 cm navigation-mesh metrics are unchanged.",
        "reference_projection_fraction": float(valid.mean()),
        "unsupported_edge_fraction": float(1 - np.mean(supported_edges)),
        "floor_connections": connections,
    }


def main():
    """Evaluate all completed runs against both navigation and physical geometry."""
    geometry = {}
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

            output = ROOT / "analysis" / (task["task_id"] + ".mesh_support.json")
            if output.exists():
                row = json.loads(output.read_text())
            else:
                row = _inspect(directory, task, geometry)
                output.parent.mkdir(exist_ok=True)
                output.write_text(json.dumps(row, indent=2) + "\n")

            rows.append(row)
            print(row["scene"], row["variant"], row["floor_connections"], flush=True)

    (ROOT / "mesh_support.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
