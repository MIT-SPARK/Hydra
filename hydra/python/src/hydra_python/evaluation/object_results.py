"""Object evaluation for saved RGB-D dataset runs."""

import csv
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from hydra_python.datasets.artifacts import load_result, write_json
from hydra_python.evaluation.config import EvaluationConfig, IoUAssociation
from hydra_python.evaluation.objects import (
    Object,
    box_iou,
    graph_objects,
    match_objects,
    object_box_diagnostics,
    object_scores,
)

_IOU_THRESHOLDS = (0.25, 0.5)


def reference_objects(info, category_mapping, object_labels):
    categories = {row["category_index"]: row["mpcat40_name"] for row in info["C"]}
    result = []
    for obj in info["O"]:
        label = category_mapping.get(categories.get(obj["category_index"]), 0)
        if label not in object_labels:
            continue

        third_axis = np.cross(obj["a0"], obj["a1"])
        axes = np.column_stack((obj["a0"], obj["a1"], third_axis))
        extent = np.abs(axes) @ obj["r"]
        result.append(
            Object.from_box(
                obj["object_index"] + 1,
                label,
                [obj["pos"] - extent, obj["pos"] + extent],
            )
        )

    return result


def scannet_reference(scene, object_labels):
    """Read ScanNet NYU40 instance boxes in the native sensor trajectory frame."""
    try:
        from plyfile import PlyData
    except ImportError as error:
        raise ImportError(
            "Install hydra_python[evaluation] to read ScanNet PLY geometry"
        ) from error

    root = Path(scene["path"])
    name = scene["scene_id"]
    labels_path = Path(
        scene["options"].get(
            "category_file", root.parent.parent / "scannetv2-labels.combined.tsv"
        )
    )
    with labels_path.open() as stream:
        categories = {
            row["raw_category"]: int(row["nyu40id"])
            for row in csv.DictReader(stream, delimiter="\t")
        }

    vertices = PlyData.read(root / f"{name}_vh_clean_2.ply")["vertex"]
    vertices = np.column_stack([vertices[axis] for axis in ("x", "y", "z")])
    segmentation = json.loads(
        (root / f"{name}_vh_clean_2.0.010000.segs.json").read_text()
    )
    segments = np.asarray(segmentation["segIndices"])
    if len(segments) != len(vertices):
        raise ValueError("ScanNet segmentation and reference mesh vertex counts differ")

    groups = json.loads((root / f"{name}.aggregation.json").read_text())["segGroups"]
    result = []
    for group in groups:
        label = categories.get(group["label"], 0)
        if label not in object_labels:
            continue

        points = vertices[np.isin(segments, group["segments"])]
        if not len(points):
            continue

        result.append(
            Object.from_box(
                group["objectId"] + 1, label, [points.min(axis=0), points.max(axis=0)]
            )
        )

    return result


def object_reference(task, *, mp3d_info=None):
    """Load reference boxes, optionally reusing already loaded MP3D annotations."""
    scene = task["scene"]
    if scene["dataset"] == "scannet":
        return scannet_reference(scene, task["labelspace"]["object_labels"])

    if scene["dataset"] == "mp3d":
        from spark_dsg.mp3d import load_mp3d_info

        if mp3d_info is None:
            root = Path(scene["path"])
            mp3d_info = load_mp3d_info(root / f"{scene['scene_id']}.house")

        return reference_objects(
            mp3d_info,
            scene["options"]["category_mapping"],
            task["labelspace"]["object_labels"],
        )

    raise ValueError(f"Object references are unavailable for {scene['dataset']}")


def result_metadata(task):
    """Identify the scene, predictions, and input geometry used for evaluation."""
    scene = task["scene"]
    habitat = scene["dataset"] in ("hm3d", "mp3d")
    return {
        "scene": scene["scene_id"],
        "semantics": task["semantics"]["type"],
        "depth_source": scene["options"].get(
            "depth_source", "rendered" if habitat else "native"
        ),
        "annotation_depth_tolerance_m": scene["options"].get(
            "annotation_depth_tolerance_m", 0.0
        ),
    }


def object_report(directory, task, graph, reference, config):
    """Build the shared object section from one loaded graph and reference."""
    from hydra_python.evaluation.object_surfaces import object_surface_scores

    predictions = graph_objects(graph)
    visibility = json.loads((directory / "visible_objects.json").read_text())
    visible = [obj for obj in reference if visibility.get(str(obj.id), 0) >= 3]
    result = {
        "association": config.object_association.model_dump(),
        "aabb": {},
        "visible_diagnostics": object_box_diagnostics(predictions, visible),
    }
    thresholds = {0.05, 0.1, *_IOU_THRESHOLDS}
    if config.object_association.method == "iou":
        thresholds.add(config.object_association.threshold)

    for population, targets in (("all", reference), ("visible", visible)):
        matches = match_objects(predictions, targets, config.object_association)
        result[population] = asdict(object_scores(predictions, targets, matches))
        for threshold in sorted(thresholds):
            gated = (
                matches
                if config.object_association == IoUAssociation(threshold=threshold)
                else match_objects(
                    predictions, targets, IoUAssociation(threshold=threshold)
                )
            )
            result["aabb"].setdefault(str(threshold), {})[population] = asdict(
                object_scores(predictions, targets, gated)
            )

        if population == "visible" and (directory / "object_surfaces.npz").exists():
            with np.load(directory / "object_surfaces.npz") as surfaces:
                result["surfaces"] = object_surface_scores(
                    graph, predictions, targets, surfaces, matches
                )

    observed_path = directory / "observed_objects.json"
    if observed_path.exists():
        voxel_size = (
            task["hydra"]
            .get("active_window", {})
            .get("tracker", {})
            .get("voxel_size", 0.1)
        )
        result["annotation_geometry"] = observed_object_scores(
            predictions, visible, json.loads(observed_path.read_text()), voxel_size
        )

    return result


def evaluate_object_result(directory):
    """Score a saved result against instance annotations and optional surfaces."""
    directory = Path(directory)
    task = json.loads((directory / "task.json").read_text())
    config = EvaluationConfig.model_validate(task.get("evaluation") or {})
    graph = load_result(directory)
    reference = object_reference(task)
    result = {
        **result_metadata(task),
        "objects": object_report(directory, task, graph, reference, config),
    }
    write_json(directory / "object_metrics.json", result)
    return result


def observed_object_scores(predictions, reference, bounds, voxel_size):
    """Distinguish recovery of observed surfaces from recovery of full object extents."""
    if not np.isfinite(voxel_size) or voxel_size <= 0:
        raise ValueError("Object observation voxel size must be finite and positive")

    annotation_boxes = []
    overlaps = []
    for obj in reference:
        observed = bounds.get(str(obj.id))
        if observed is None:
            continue

        cells = np.floor(np.asarray(observed) / voxel_size)
        lower = cells[0] * voxel_size
        upper = (cells[1] + 1) * voxel_size
        box = np.array([lower, upper])
        annotation_boxes.append(Object.from_box(obj.id, obj.label, box))
        overlaps.append({"id": obj.id, "iou": box_iou(box, obj.box)})

    result = {"per_instance_iou": overlaps}
    for name, candidates, targets in (
        ("full_extent", annotation_boxes, reference),
        ("observed_extent", predictions, annotation_boxes),
    ):
        result[name] = {}
        for threshold in _IOU_THRESHOLDS:
            matches = match_objects(
                candidates, targets, IoUAssociation(threshold=threshold)
            )
            result[name][str(threshold)] = asdict(
                object_scores(candidates, targets, matches)
            )

    return result
