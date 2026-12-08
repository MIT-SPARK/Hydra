"""Accuracy and coverage of extracted object geometry against visible annotated depth."""

import numpy as np


def point_surface_scores(prediction, reference, thresholds=(0.05, 0.1)):
    """Measure nearest-point precision and recall at metric distance thresholds."""
    from scipy.spatial import cKDTree

    prediction = np.asarray(prediction, dtype=float).reshape(-1, 3)
    reference = np.asarray(reference, dtype=float).reshape(-1, 3)
    if not np.isfinite(prediction).all() or not np.isfinite(reference).all():
        raise ValueError("Surface points must be finite")

    if any(not np.isfinite(t) or t <= 0 for t in thresholds):
        raise ValueError("Surface thresholds must be finite and positive")

    forward = (
        cKDTree(reference).query(prediction)[0]
        if len(reference)
        else np.full(len(prediction), np.inf)
    )
    reverse = (
        cKDTree(prediction).query(reference)[0]
        if len(prediction)
        else np.full(len(reference), np.inf)
    )
    return {
        str(threshold): {
            "precision": float(np.mean(forward <= threshold))
            if len(prediction)
            else 0.0,
            "recall": float(np.mean(reverse <= threshold)) if len(reference) else 0.0,
        }
        for threshold in thresholds
    }


def sample_object_shape(attributes):
    """Return world points, sampling triangle surfaces at roughly one-centimeter spacing."""
    from hydra_python.evaluation.geometry import sample_navmesh

    mesh = attributes.mesh()
    vertices = np.asarray(mesh.get_vertices())[:3].T
    faces = np.asarray(mesh.get_faces()).T
    if len(faces):
        triangles = vertices[faces]
        area = (
            np.linalg.norm(
                np.cross(
                    triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
                ),
                axis=1,
            ).sum()
            / 2
        )
        vertices = sample_navmesh(
            vertices, faces, count=max(1000, min(100000, int(area / 0.0001)))
        )

    return vertices + attributes.bounding_box.world_P_center


def object_surface_scores(graph, reference, surfaces):
    """Score category-aware one-to-one IoU matches, assigning zero to missed objects."""
    from scipy.optimize import linear_sum_assignment

    from hydra_python.evaluation.object_results import graph_object_boxes
    from hydra_python.evaluation.objects import box_iou

    nodes = list(graph.get_layer("OBJECTS").nodes)
    predictions = graph_object_boxes(graph)
    targets = list(reference)
    overlap = np.zeros((len(predictions), len(targets)))
    for i, prediction in enumerate(predictions):
        for j, target in enumerate(targets):
            if prediction["label"] == target["label"]:
                overlap[i, j] = box_iou(prediction["box"], target["box"])

    valid = overlap >= 0.25
    rows, cols = linear_sum_assignment(
        -(valid * (min(overlap.shape, default=0) + 1 + overlap))
    )
    matches = {j: i for i, j in zip(rows, cols) if valid[i, j]}
    result = []
    for j, target in enumerate(targets):
        prediction = (
            sample_object_shape(nodes[matches[j]].attributes)
            if j in matches
            else np.empty((0, 3))
        )
        observed = surfaces.get(str(target["id"]), np.empty((0, 3)))
        result.append(
            {
                "reference_id": target["id"],
                "prediction_id": predictions[matches[j]]["id"]
                if j in matches
                else None,
                "predicted_points": len(prediction),
                "reference_points": len(observed),
                "scores": point_surface_scores(prediction, observed),
            }
        )

    return {
        "per_object": result,
        "missing_reference_geometry": [
            obj["reference_id"] for obj in result if not obj["reference_points"]
        ],
        "macro": {
            str(threshold): {
                metric: float(
                    np.mean([obj["scores"][str(threshold)][metric] for obj in result])
                )
                if result
                else None
                for metric in ("precision", "recall")
            }
            for threshold in (0.05, 0.1)
        },
    }
