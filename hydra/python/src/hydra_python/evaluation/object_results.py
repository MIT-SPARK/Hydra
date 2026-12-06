"""Object evaluation for saved RGB-D dataset runs."""

import csv
import json
from pathlib import Path

import numpy as np

from hydra_python.evaluation.objects import (
    box_iou,
    object_box_diagnostics,
    object_scores,
)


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


def graph_object_boxes(graph):
    """Convert graph bounding boxes to world-frame axis-aligned envelopes."""
    result = []
    for node in graph.get_layer("OBJECTS").nodes:
        corners = np.asarray(node.attributes.bounding_box.corners())
        result.append(
            {
                "id": node.id.value,
                "label": node.attributes.semantic_label,
                "box": [corners.min(axis=0), corners.max(axis=0)],
            }
        )

    return result


def object_reference(task):
    scene = task["scene"]
    if scene["dataset"] == "scannet":
        return scannet_reference(scene, task["labelspace"]["object_labels"])

    if scene["dataset"] == "mp3d":
        from spark_dsg.mp3d import load_mp3d_info

        from hydra_python.evaluation.mp3d import reference_objects

        root = Path(scene["path"])
        info = load_mp3d_info(root / f"{scene['scene_id']}.house")
        return reference_objects(
            info,
            scene["options"]["category_mapping"],
            task["labelspace"]["object_labels"],
        )

    raise ValueError(f"Object references are unavailable for {scene['dataset']}")


def evaluate_object_result(directory):
    """Score saved objects and diagnose annotation geometry and size filtering."""
    from hydra_python.datasets.artifacts import load_result, write_json

    directory = Path(directory)
    task = json.loads((directory / "task.json").read_text())
    reference = object_reference(task)
    visibility = json.loads((directory / "visible_objects.json").read_text())
    visible = [obj for obj in reference if visibility.get(str(obj["id"]), 0) >= 3]
    predictions = graph_object_boxes(load_result(directory))
    volumes = np.array(
        [np.prod(np.asarray(obj["box"])[1] - obj["box"][0]) for obj in visible]
    )
    result = {
        "scene": task["scene"]["scene_id"],
        "semantics": task["semantics"]["type"],
        "reference": {
            "all": len(reference),
            "visible": len(visible),
            "visible_below_volume_m3": {
                str(threshold): int(np.sum(volumes < threshold))
                for threshold in (0.001, 0.01, 0.1)
            },
        },
        "objects_aabb": {
            str(threshold): {
                "all": object_scores(predictions, reference, threshold),
                "visible": object_scores(predictions, visible, threshold),
            }
            for threshold in (0.25, 0.5)
        },
        "visible_object_diagnostics": object_box_diagnostics(predictions, visible),
    }
    observed_path = directory / "observed_objects.json"
    if observed_path.exists():
        bounds = json.loads(observed_path.read_text())
        voxel_size = task["hydra"]["active_window"]["tracker"].get("voxel_size", 0.1)
        result["annotation_geometry"] = observed_object_scores(
            predictions, visible, bounds, voxel_size
        )

    write_json(directory / "object_metrics.json", result)
    return result


def observed_object_scores(predictions, reference, bounds, voxel_size):
    """Distinguish recovery of observed surfaces from recovery of full object extents."""
    annotation_boxes = []
    overlaps = []
    for obj in reference:
        if str(obj["id"]) not in bounds:
            continue

        box = np.asarray(bounds[str(obj["id"])])
        box = np.array(
            [
                np.floor(box[0] / voxel_size) * voxel_size,
                (np.floor(box[1] / voxel_size) + 1) * voxel_size,
            ]
        )
        annotation_boxes.append({**obj, "box": box})
        overlaps.append({"id": obj["id"], "iou": box_iou(box, obj["box"])})

    return {
        "per_instance_iou": overlaps,
        "full_extent": {
            str(threshold): object_scores(annotation_boxes, reference, threshold)
            for threshold in (0.25, 0.5)
        },
        "observed_extent": {
            str(threshold): object_scores(predictions, annotation_boxes, threshold)
            for threshold in (0.25, 0.5)
        },
    }
