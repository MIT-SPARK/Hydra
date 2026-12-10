"""Object evaluation for saved RGB-D dataset runs."""

import csv
import json
from pathlib import Path

import numpy as np

from hydra_python.datasets.artifacts import load_result, write_json
from hydra_python.evaluation.objects import (
    DEFAULT_ASSOCIATION_IOU,
    box_iou,
    graph_object_boxes,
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
            {
                "id": obj["object_index"] + 1,
                "label": label,
                "box": [obj["pos"] - extent, obj["pos"] + extent],
            }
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
            {
                "id": group["objectId"] + 1,
                "label": label,
                "box": [points.min(axis=0), points.max(axis=0)],
            }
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


def _reference_counts(reference, visible):
    volumes = []
    for obj in visible:
        lower, upper = np.asarray(obj["box"])
        volumes.append(np.prod(upper - lower))

    volumes = np.asarray(volumes)
    return {
        "all": len(reference),
        "visible": len(visible),
        "visible_below_volume_m3": {
            str(threshold): int(np.count_nonzero(volumes < threshold))
            for threshold in (0.001, 0.01, 0.1)
        },
    }


def _visible_objects(reference, visibility):
    return [obj for obj in reference if visibility.get(str(obj["id"]), 0) >= 3]


def get_association_iou(task):
    """Read the minimum box overlap used for detection and surface associations."""
    value = task.get("evaluation", {}).get(
        "object_association_iou", DEFAULT_ASSOCIATION_IOU
    )
    threshold = float(value)
    if not 0 < threshold <= 1:
        raise ValueError("Object association IoU must be in (0, 1]")

    return threshold


def object_metrics(
    predictions, reference, visibility, association_iou=DEFAULT_ASSOCIATION_IOU
):
    """Report full-scene and visible-object scores using the same matching policy."""
    visible = _visible_objects(reference, visibility)
    thresholds = {0.05, DEFAULT_ASSOCIATION_IOU, *_IOU_THRESHOLDS, association_iou}
    scores = {
        str(threshold): {
            "all": object_scores(predictions, reference, threshold),
            "visible": object_scores(predictions, visible, threshold),
        }
        for threshold in sorted(thresholds)
    }
    return {
        "reference": _reference_counts(reference, visible),
        "objects_aabb": scores,
        "object_association": {
            "iou_threshold": association_iou,
            **scores[str(association_iou)],
        },
        "visible_object_diagnostics": object_box_diagnostics(predictions, visible),
    }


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


def evaluate_object_result(directory):
    """Score saved objects and diagnose annotation geometry and size filtering."""
    directory = Path(directory)
    task = json.loads((directory / "task.json").read_text())
    reference = object_reference(task)
    visibility = json.loads((directory / "visible_objects.json").read_text())
    graph = load_result(directory)
    predictions = graph_object_boxes(graph)
    association_iou = get_association_iou(task)
    result = {
        **result_metadata(task),
        **object_metrics(predictions, reference, visibility, association_iou),
    }
    observed_path = directory / "observed_objects.json"
    if observed_path.exists():
        bounds = json.loads(observed_path.read_text())
        active_window = task["hydra"].get("active_window", {})
        voxel_size = active_window.get("tracker", {}).get("voxel_size", 0.1)
        result["annotation_geometry"] = observed_object_scores(
            predictions, _visible_objects(reference, visibility), bounds, voxel_size
        )

    surfaces_path = directory / "object_surfaces.npz"
    if surfaces_path.exists():
        from hydra_python.evaluation.object_surfaces import object_surface_scores

        with np.load(surfaces_path) as surfaces:
            visible = _visible_objects(reference, visibility)
            result["object_surfaces"] = object_surface_scores(
                graph, visible, surfaces, association_iou
            )

    write_json(directory / "object_metrics.json", result)
    return result


def observed_object_scores(predictions, reference, bounds, voxel_size):
    """Distinguish recovery of observed surfaces from recovery of full object extents."""
    if not np.isfinite(voxel_size) or voxel_size <= 0:
        raise ValueError("Object observation voxel size must be finite and positive")

    annotation_boxes = []
    overlaps = []
    for obj in reference:
        observed = bounds.get(str(obj["id"]))
        if observed is None:
            continue

        cells = np.floor(np.asarray(observed) / voxel_size)
        lower = cells[0] * voxel_size
        upper = (cells[1] + 1) * voxel_size
        box = np.array([lower, upper])
        annotation_boxes.append({**obj, "box": box})
        overlaps.append({"id": obj["id"], "iou": box_iou(box, obj["box"])})

    return {
        "per_instance_iou": overlaps,
        "full_extent": {
            str(threshold): object_scores(annotation_boxes, reference, threshold)
            for threshold in _IOU_THRESHOLDS
        },
        "observed_extent": {
            str(threshold): object_scores(predictions, annotation_boxes, threshold)
            for threshold in _IOU_THRESHOLDS
        },
    }
