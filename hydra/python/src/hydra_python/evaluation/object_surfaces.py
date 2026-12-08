"""Accuracy and coverage of extracted object geometry against visible annotated depth."""

import numpy as np

from hydra_python.evaluation.geometry import sample_navmesh, triangle_areas
from hydra_python.evaluation.objects import (
    DEFAULT_ASSOCIATION_IOU,
    graph_object_boxes,
    match_object_boxes,
)

_SURFACE_THRESHOLDS_M = (0.05, 0.1)


def point_surface_scores(prediction, reference, thresholds=_SURFACE_THRESHOLDS_M):
    """Measure nearest-point precision and recall at metric distance thresholds."""
    from scipy.spatial import cKDTree

    prediction = np.asarray(prediction, dtype=float).reshape(-1, 3)
    reference = np.asarray(reference, dtype=float).reshape(-1, 3)
    if not np.isfinite(prediction).all() or not np.isfinite(reference).all():
        raise ValueError("Surface points must be finite")

    if any(not np.isfinite(t) or t <= 0 for t in thresholds):
        raise ValueError("Surface thresholds must be finite and positive")

    if not len(prediction) or not len(reference):
        return {str(t): {"precision": 0.0, "recall": 0.0} for t in thresholds}

    forward = cKDTree(reference).query(prediction)[0]
    reverse = cKDTree(prediction).query(reference)[0]
    return {
        str(threshold): {
            "precision": float(np.mean(forward <= threshold)),
            "recall": float(np.mean(reverse <= threshold)),
        }
        for threshold in thresholds
    }


def sample_object_shape(attributes):
    """Sample a Khronos object's mesh or point cloud in world coordinates."""
    mesh = attributes.mesh()
    vertices = np.asarray(mesh.get_vertices())[:3].T
    faces = np.asarray(mesh.get_faces()).T
    if len(faces):
        area = triangle_areas(vertices[faces]).sum()
        count = max(1000, min(100000, int(area / 0.0001)))
        vertices = sample_navmesh(vertices, faces, count=count)

    return vertices + attributes.bounding_box.world_P_center


def object_surface_scores(
    graph, reference, surfaces, association_iou=DEFAULT_ASSOCIATION_IOU
):
    """Score category-aware one-to-one IoU matches, assigning zero to missed objects."""
    nodes = list(graph.get_layer("OBJECTS").nodes)
    predictions = graph_object_boxes(graph)
    targets = list(reference)
    pairs, _ = match_object_boxes(predictions, targets, association_iou)
    matches = {target: (prediction, iou) for prediction, target, iou in pairs}
    result = []
    for j, target in enumerate(targets):
        match = matches.get(j)
        prediction = np.empty((0, 3))
        prediction_id = None
        iou = None
        if match is not None:
            index, iou = match
            prediction = _graph_object_points(graph, nodes[index].attributes)
            prediction_id = predictions[index]["id"]

        observed = surfaces.get(str(target["id"]), np.empty((0, 3)))
        result.append(
            {
                "reference_id": target["id"],
                "prediction_id": prediction_id,
                "iou": iou,
                "predicted_points": len(prediction),
                "reference_points": len(observed),
                "scores": point_surface_scores(prediction, observed),
            }
        )

    matched = [
        obj
        for obj in result
        if obj["prediction_id"] is not None and obj["reference_points"]
    ]
    return {
        "association_iou": association_iou,
        "matched_objects": len(pairs),
        "scored_matches": len(matched),
        "per_object": result,
        "missing_reference_geometry": [
            obj["reference_id"] for obj in result if not obj["reference_points"]
        ],
        "macro": _macro_surface_scores(result),
        "matched_macro": _macro_surface_scores(matched),
    }


def _graph_object_points(graph, attributes):
    import spark_dsg

    if isinstance(attributes, spark_dsg.KhronosObjectAttributes):
        return sample_object_shape(attributes)

    mesh = graph.mesh
    if mesh is None:
        return np.empty((0, 3))

    points = [mesh.pos(index) for index in attributes.mesh_connections]
    return np.asarray(points, dtype=float).reshape(-1, 3)


def _macro_surface_scores(objects):
    result = {}
    for threshold in _SURFACE_THRESHOLDS_M:
        scores = {}
        for metric in ("precision", "recall"):
            values = [obj["scores"][str(threshold)][metric] for obj in objects]
            scores[metric] = float(np.mean(values)) if values else None

        result[str(threshold)] = scores

    return result
