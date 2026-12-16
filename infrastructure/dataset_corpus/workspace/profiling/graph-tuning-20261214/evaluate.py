"""Score native objects, floor coverage, and annotated or structural region quality."""

import hashlib
import json
from dataclasses import asdict
from pathlib import Path

import networkx as nx
import numpy as np
import trimesh
from hydra_python.datasets.artifacts import load_result, write_json
from hydra_python.evaluation import evaluator_fingerprint as _native_fingerprint
from hydra_python.evaluation.config import CentroidAssociation, EvaluationConfig
from hydra_python.evaluation.geometry import assign_places, footprint_samples
from hydra_python.evaluation.mp3d import evaluate_mp3d, graph_places
from hydra_python.evaluation.object_results import object_reference, object_report
from hydra_python.evaluation.objects import (
    Object,
    graph_objects,
    match_objects,
    object_scores,
)
from hydra_python.evaluation.region_results import evaluate_region_result
from references import ROOT, _floor_samples
from scipy.spatial import cKDTree


def _source_fingerprint():
    digest = hashlib.sha256()
    for name in ["evaluate.py", "references.py"]:
        digest.update((ROOT / name).read_bytes())

    digest.update(_native_fingerprint().encode())
    return digest.hexdigest()


_STUDY_FINGERPRINT = _source_fingerprint()


def study_fingerprint():
    """Identify the metric implementation loaded by this process."""
    return _STUDY_FINGERPRINT


def _objects(task):
    kind = task["scene"]["dataset"]
    name = task["scene"]["scene_id"]
    if kind in ("mp3d", "scannet"):
        return object_reference(task)

    rows = json.loads((ROOT / (name + ".mesh_reference.json")).read_text())["objects"]
    return [
        Object.from_box(row["id"], row["label"], row["box"])
        for row in rows
        if row["label"] in task["labelspace"]["object_labels"]
    ]


def _floor_points(task):
    kind = task["scene"]["dataset"]
    name = task["scene"]["scene_id"]
    suffix = ".geometry.npz"
    if kind in ("mp3d", "hm3d"):
        suffix = ".navmesh.geometry.npz"
    elif kind == "scannet":
        suffix = ".floor-and-stair.geometry.npz"

    cache = ROOT / (name + suffix)
    if cache.exists():
        with np.load(cache) as data:
            return data["floor_points"]

    if kind in ("mp3d", "hm3d"):
        import habitat_sim
        from hydra_python.evaluation.geometry import sample_mesh

        nav = habitat_sim.PathFinder()
        assert nav.load_nav_mesh(str(ROOT / (name + ".navmesh")))
        vertices = np.asarray(nav.build_navmesh_vertices())[:, [0, 2, 1]] * [1, -1, 1]
        points = sample_mesh(
            vertices,
            np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3),
            count=100000,
        )
    else:
        path = Path(task["scene"]["path"])
        mesh = trimesh.load(path / (name + "_vh_clean_2.ply"), process=False)
        segmentation = np.asarray(
            json.loads((path / (name + "_vh_clean_2.0.010000.segs.json")).read_text())[
                "segIndices"
            ]
        )
        groups = json.loads((path / (name + ".aggregation.json")).read_text())[
            "segGroups"
        ]
        labels = np.zeros(len(mesh.vertices), dtype=int)
        for group in groups:
            if group["label"] in (
                "floor",
                "stair",
                "stairs",
                "staircase",
                "step",
                "steps",
            ):
                labels[np.isin(segmentation, group["segments"])] = 1

        points = _floor_samples(mesh, labels, [1])

    np.savez_compressed(cache, floor_points=points)
    return points


def _floor_levels(task, points):
    kind = task["scene"]["dataset"]
    if kind == "mp3d":
        path = Path(task["scene"]["path"]) / (task["scene"]["scene_id"] + ".house")
        return sorted(
            float(line.split()[6])
            for line in path.read_text().splitlines()
            if line.startswith("L ")
        )

    if kind == "hm3d":
        data = json.loads(
            (ROOT / (task["scene"]["scene_id"] + ".scene_info.json")).read_text()
        )
        return [level["lower"] + 0.25 for level in data["levels"]]

    from scipy.signal import find_peaks

    lower = np.floor(points[:, 2].min() / 0.1) * 0.1 - 0.1
    bins = np.arange(lower, points[:, 2].max() + 0.2, 0.1)
    counts, edges = np.histogram(points[:, 2], bins)
    peaks, _ = find_peaks(np.pad(counts, (1, 1)))
    candidates = sorted(peaks - 1, key=lambda i: -counts[i])
    levels = []
    for index in candidates:
        if counts[index] < counts.max() * 0.1:
            continue

        height = float((edges[index] + edges[index + 1]) / 2)
        if all(abs(height - previous) >= 1.5 for previous in levels):
            levels.append(height)

    return sorted(levels)


def _place_scores(task, graph, directory):
    points = _floor_points(task)
    if not len(points):
        raise ValueError("Reference floor is empty")

    places = graph_places(graph)
    assigned = assign_places(points, places, height_tolerance=0.2)
    observed = np.load(directory / "observed_surfaces.npy")
    if task["scene"]["dataset"] == "scannet":
        path = Path(task["scene"]["path"]) / (
            task["scene"]["scene_id"] + ".aggregation.json"
        )
        groups = json.loads(path.read_text())["segGroups"]
        ids = [
            str(group["objectId"] + 1)
            for group in groups
            if group["label"] in ("stair", "stairs", "staircase", "step", "steps")
        ]
        with np.load(directory / "object_surfaces.npz") as surfaces:
            observed = np.concatenate(
                [observed, *(surfaces[key] for key in ids if key in surfaces)]
            )
    observed_mask = (
        cKDTree(observed).query(points, distance_upper_bound=0.2)[0] < np.inf
    )
    footprints = footprint_samples(places, count=30000)
    supported = cKDTree(points).query(footprints, distance_upper_bound=0.2)[0] < np.inf
    components = nx.Graph()
    nodes = list(graph.get_layer("PLACES").nodes)
    components.add_nodes_from(n.id.value for n in nodes)
    components.add_edges_from(
        (e.source, e.target) for e in graph.get_layer("PLACES").edges
    )
    levels = _floor_levels(task, points)
    by_floor = []
    for level, height in enumerate(levels):
        mask = np.abs(points[:, 2] - height) <= 0.75
        if not mask.any():
            continue

        seen = mask & observed_mask
        by_floor.append(
            {
                "floor": level,
                "height_m": height,
                "reference_samples": int(mask.sum()),
                "observed_samples": int(seen.sum()),
                "coverage": float((assigned[mask] != 0).mean()),
                "observed_coverage": float((assigned[seen] != 0).mean())
                if seen.any()
                else None,
            }
        )

    return {
        "reference": "Navigation mesh"
        if task["scene"]["dataset"] in ("mp3d", "hm3d")
        else "Annotated native floor mesh",
        "height_tolerance_m": 0.2,
        "support_tolerance_m": 0.2,
        "nodes": len(nodes),
        "components": nx.number_connected_components(components),
        "reference_coverage": float((assigned != 0).mean()),
        "observation_coverage": float(observed_mask.mean()),
        "observed_coverage": float((assigned[observed_mask] != 0).mean())
        if observed_mask.any()
        else None,
        "footprint_precision": float(supported.mean()) if len(supported) else 0.0,
        "floors": by_floor,
    }


def _object_scores(directory, task, graph, config):
    reference = _objects(task)
    report = object_report(directory, task, graph, reference, config)
    visibility = json.loads((directory / "visible_objects.json").read_text())
    visible = [obj for obj in reference if visibility.get(str(obj.id), 0) >= 3]
    predicted = graph_objects(graph)
    report["centroid_0.5m"] = {}
    for population, targets in [("all", reference), ("visible", visible)]:
        matches = match_objects(predicted, targets, CentroidAssociation(threshold=0.5))
        report["centroid_0.5m"][population] = asdict(
            object_scores(predicted, targets, matches)
        )

    report["visible_category_mismatch_candidates"] = sum(
        row["best_any_category_iou"] >= 0.25 and row["best_same_category_iou"] < 0.25
        for row in report["visible_diagnostics"]
    )
    return report


def evaluate(directory):
    """Write a comparable report, retaining native reports and scoring scopes."""
    directory = Path(directory)
    task = json.loads((directory / "task.json").read_text())
    graph = load_result(directory)
    config = EvaluationConfig.model_validate(task["evaluation"])
    objects = _object_scores(directory, task, graph, config)
    write_json(directory / "object_metrics.json", {"objects": objects})
    places = _place_scores(task, graph, directory)
    rooms = list(graph.get_layer("ROOMS").nodes)
    nodes = list(graph.get_layer("PLACES").nodes)
    region_summary = {
        "regions": len(rooms),
        "places_with_region": sum(n.get_parent() is not None for n in nodes),
        "accuracy_available": task["scene"]["dataset"] in ("mp3d", "hm3d"),
    }
    if task["scene"]["dataset"] in ("mp3d", "hm3d"):
        region_summary.update(evaluate_region_result(directory))

    if task["scene"]["dataset"] == "mp3d":
        # Full MP3D evaluator additionally checks physical edge support and floor connectivity.
        native = evaluate_mp3d(directory, samples=30000)
        places["physical_floor_connectivity"] = native["connectivity"]
        places["unsupported_edge_fraction"] = native["unsupported_edge_fraction"]
        places["native_floor_coverage"] = native["floors"]

    result = json.loads((directory / "result.json").read_text())
    summary = {
        "study_version": 3,
        "study_evaluator_sha256": study_fingerprint(),
        "task_id": task["task_id"],
        "dataset": task["scene"]["dataset"],
        "scene": task["scene"]["scene_id"],
        "semantics": task["semantics"]["type"],
        "variant": task["provenance"]["variant"],
        "split": task["provenance"]["split"],
        "frames": result["frames_processed"],
        "duration_s": result["duration_s"],
        "objects": objects,
        "places": places,
        "regions": region_summary,
    }
    write_json(directory / "study_metrics.json", summary)
    return summary
