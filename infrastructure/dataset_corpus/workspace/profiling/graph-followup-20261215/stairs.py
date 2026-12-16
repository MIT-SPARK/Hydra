"""Inspect supported stair edges and geometry at both reconstruction resolutions."""

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from sklearn.cluster import DBSCAN

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))

from evaluate import _floor_levels, _floor_points
from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import assign_places
from hydra_python.evaluation.mp3d import (
    _floor_connections,
    _graph_edge_support,
    graph_places,
)


def _inspect(directory, task, nav, vertices, faces, reference, levels):
    graph = load_result(directory)
    study = json.loads((directory / "study_metrics.json").read_text())
    supported = _graph_edge_support(graph, vertices, faces)
    distances = np.abs(reference[:, 2, None] - np.asarray(levels)[None, :])
    floors = distances.argmin(axis=1)
    known = distances.min(axis=1) <= 0.75
    observed = (
        cKDTree(np.load(directory / "observed_surfaces.npy")).query(reference)[0] <= 0.2
    )
    connections = _floor_connections(
        graph, nav, reference, floors, known, observed, supported
    )
    if task["scene"]["dataset"] == "mp3d":
        connections = study["places"]["physical_floor_connectivity"]
    edges = list(graph.get_layer("PLACES").edges)
    segments = np.array(
        [
            [
                graph.get_node(edge.source).attributes.position,
                graph.get_node(edge.target).attributes.position,
            ]
            for edge in edges
        ]
    )
    nodes = np.array(
        [node.attributes.position for node in graph.get_layer("PLACES").nodes]
    )
    mesh = trimesh.load(directory / "backend/mesh.ply", process=False)
    result = {
        "directory": str(directory),
        "resolution_m": task["hydra"]["active_window"]["volumetric_map"]["voxel_size"],
        "edge_count": len(edges),
        "unsupported_edge_fraction": 1 - float(np.mean(supported)),
        "physical_floor_connectivity": connections,
        "floor_coverage": study["places"]["reference_coverage"],
        "floor_precision": study["places"]["footprint_precision"],
        "region_f1": study["regions"]["hovsg_overlap"]["f1"],
        "definition": "Every edge sample (10 cm spacing) must have navmesh support within 20 cm vertically. MP3D retains the pilot's native house-based floor assignment; HM3D uses nearest declared elevation within 75 cm. Both are island-aware.",
    }
    (directory / "stair_diagnostics.json").write_text(json.dumps(result, indent=2))
    np.savez_compressed(
        directory / "stair_edges.npz",
        segments=segments,
        supported=supported,
        nodes=nodes,
    )
    return result, nodes, segments, np.asarray(supported), np.asarray(mesh.vertices)


def main():
    """Score and plot each completed pair against the frozen navigation mesh."""
    import habitat_sim

    summaries = []
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    for task in tasks:
        if not task["provenance"]["variant"].endswith("stairs-v0.05"):
            continue

        fine = ROOT / "results" / task["task_id"]
        if not (fine / "study_metrics.json").exists():
            continue

        name = task["scene"]["scene_id"]
        baseline = PILOT / "results" / task["provenance"]["parent_task_id"]
        nav = habitat_sim.PathFinder()
        if not nav.load_nav_mesh(str(PILOT / (name + ".navmesh"))):
            raise RuntimeError("Frozen navigation mesh could not be loaded")

        vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
        faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
        reference = _floor_points(task)
        levels = _floor_levels(task, reference)
        pair = []
        for directory in (baseline, fine):
            settings = json.loads((directory / "task.json").read_text())
            pair.append(
                _inspect(directory, settings, nav, vertices, faces, reference, levels)
            )

        poses = np.asarray(task["scene"]["options"]["resolved_trajectory"])
        positions = poses[:, :3, 3] @ WORLD_T_HABITAT[:3, :3].T
        changing = np.r_[False, np.abs(np.diff(positions[:, 2])) > 0.03]
        stair_positions = positions[changing]
        labels = DBSCAN(eps=1.0, min_samples=1).fit_predict(stair_positions[:, :2])
        plots = []
        areas = []
        for label in np.unique(labels):
            route = stair_positions[labels == label]
            center = route[:, :2].mean(axis=0)
            _, _, directions = np.linalg.svd(route[:, :2] - center, full_matrices=False)
            direction = directions[0]
            radius = np.linalg.norm(route[:, :2] - center, axis=1).max() + 1.0
            area = {
                "center_xy": center.tolist(),
                "radius_m": float(radius),
                "resolutions": [],
            }
            fig, axes = plt.subplots(1, 2, figsize=(12, 5), sharex=True, sharey=True)
            for ax, (metrics, nodes, segments, supported, mesh) in zip(axes, pair):
                for points, color, size, title in (
                    (reference, "0.65", 2, "navmesh"),
                    (mesh, "#1976d2", 1, "reconstruction"),
                ):
                    mask = np.linalg.norm(points[:, :2] - center, axis=1) <= radius
                    local = points[mask]
                    if title == "reconstruction" and len(local) > 20000:
                        local = local[np.linspace(0, len(local) - 1, 20000).astype(int)]

                    ax.scatter(
                        (local[:, :2] - center) @ direction,
                        local[:, 2],
                        c=color,
                        s=size,
                        alpha=0.2,
                        label=title,
                        rasterized=True,
                    )

                mask = np.linalg.norm(nodes[:, :2] - center, axis=1) <= radius
                ax.scatter(
                    (nodes[mask, :2] - center) @ direction,
                    nodes[mask, 2],
                    c="black",
                    s=10,
                    label="places",
                )
                for segment, valid in zip(segments, supported):
                    if not (
                        np.linalg.norm(segment[:, :2] - center, axis=1) <= radius
                    ).all():
                        continue

                    ax.plot(
                        (segment[:, :2] - center) @ direction,
                        segment[:, 2],
                        color="green" if valid else "red",
                        alpha=0.65,
                        linewidth=0.8,
                    )

                ax.set_title(
                    f"{metrics['resolution_m']:g} m voxels; green supported / red unsupported edges"
                )
                ax.set_xlabel("Distance along stair axis [m]")
                ax.set_ylim(route[:, 2].min() - 2.0, route[:, 2].max() + 0.5)
                ax.grid(alpha=0.2)
                local_reference = (
                    np.linalg.norm(reference[:, :2] - center, axis=1) <= radius
                )
                stair_reference = local_reference & (
                    np.abs(reference[:, 2, None] - np.asarray(levels)[None, :]).min(
                        axis=1
                    )
                    > 0.25
                )
                samples = reference[stair_reference]
                graph = load_result(Path(metrics["directory"]))
                covered = assign_places(
                    samples, graph_places(graph), height_tolerance=0.2
                )
                local_edges = (
                    np.linalg.norm(segments[:, :, :2] - center, axis=2) <= radius
                ).all(axis=1)
                area["resolutions"].append(
                    {
                        "resolution_m": metrics["resolution_m"],
                        "stair_reference_samples": len(samples),
                        "reconstruction_vertex_coverage_20cm": float(
                            (cKDTree(mesh).query(samples)[0] <= 0.2).mean()
                        )
                        if len(samples)
                        else None,
                        "place_coverage_20cm": float((covered != 0).mean())
                        if len(samples)
                        else None,
                        "local_edges": int(local_edges.sum()),
                        "unsupported_local_edges": int(
                            (local_edges & ~supported).sum()
                        ),
                    }
                )

            axes[0].set_ylabel("World elevation [m]")
            axes[0].legend(loc="upper left")
            fig.suptitle(name + f" — stair area {int(label)} (side projection)")
            fig.tight_layout()
            path = ROOT / f"{name}-stair-{int(label)}.png"
            fig.savefig(path, dpi=150)
            plt.close(fig)
            plots.append(str(path))
            areas.append(area)

        summaries.append(
            {
                "scene": name,
                "split": task["provenance"]["split"],
                "pairs": [row[0] for row in pair],
                "plots": plots,
                "stair_areas": areas,
            }
        )

    (ROOT / "stair_comparison.json").write_text(json.dumps(summaries, indent=2))
    print(json.dumps(summaries, indent=2), flush=True)


if __name__ == "__main__":
    main()
