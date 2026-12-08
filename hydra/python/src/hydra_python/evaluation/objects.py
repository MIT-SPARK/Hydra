"""Evaluation tools for Hydra scene graphs."""

import numpy as np
from scipy.optimize import linear_sum_assignment

DEFAULT_ASSOCIATION_IOU = 0.1


def box_iou(first, second):
    """Intersection over union of axis-aligned 3D boxes, represented by min/max."""
    first = np.asarray(first)
    second = np.asarray(second)
    lower = np.maximum(first[0], second[0])
    upper = np.minimum(first[1], second[1])
    intersection = np.maximum(0, upper - lower).prod()
    first_volume = np.maximum(0, first[1] - first[0]).prod()
    second_volume = np.maximum(0, second[1] - second[0]).prod()
    union = first_volume + second_volume - intersection
    return float(intersection / union) if union else 0.0


def match_object_boxes(predictions, reference, threshold):
    """Return (prediction, reference, IoU) matches and the duplicate count."""
    if not 0 < threshold <= 1:
        raise ValueError("Object IoU threshold must be in (0, 1]")

    scores = np.zeros((len(predictions), len(reference)))
    for i, prediction in enumerate(predictions):
        for j, target in enumerate(reference):
            if prediction["label"] == target["label"]:
                scores[i, j] = box_iou(prediction["box"], target["box"])

    valid = scores >= threshold
    # Prefer more valid matches before comparing their overlap.
    match_bonus = min(scores.shape) + 1
    rewards = valid * (match_bonus + scores)
    rows, cols = linear_sum_assignment(-rewards)
    matches = [
        (int(i), int(j), float(scores[i, j])) for i, j in zip(rows, cols) if valid[i, j]
    ]
    matched_predictions = {row for row, _, _ in matches}
    unmatched = set(range(len(predictions))) - matched_predictions
    duplicate = sum(bool(valid[i].any()) for i in unmatched)
    return matches, duplicate


def object_scores(predictions, reference, threshold):
    """Match same-category boxes once; duplicates remain false positives."""
    matches, duplicate = match_object_boxes(predictions, reference, threshold)
    count = len(matches)
    precision = count / len(predictions) if predictions else 0.0
    recall = count / len(reference) if reference else 0.0
    errors = []
    for i, j, _ in matches:
        predicted_center = np.mean(predictions[i]["box"], axis=0)
        reference_center = np.mean(reference[j]["box"], axis=0)
        errors.append(np.linalg.norm(predicted_center - reference_center))

    f1 = None
    if reference:
        denominator = precision + recall
        f1 = 2 * precision * recall / denominator if denominator else 0.0

    return {
        "precision": precision,
        "recall": recall if reference else None,
        "f1": f1,
        "matched": count,
        "mean_iou": float(np.mean([iou for _, _, iou in matches])) if matches else None,
        "predicted": len(predictions),
        "reference": len(reference),
        "localization_error_m": float(np.mean(errors)) if errors else None,
        "duplicate_rate": duplicate / len(predictions) if predictions else 0.0,
    }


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


def object_box_diagnostics(predictions, reference):
    """Inspect each target's best overlap; candidates may repeat across targets.

    These diagnostics do not replace the one-to-one matches in object_scores.
    Extent ratios below one indicate shorter predicted axes in the world frame.
    """
    result = []
    for target in reference:
        best = None
        same_category_iou = 0.0
        any_category_iou = 0.0
        for candidate in predictions:
            overlap = box_iou(candidate["box"], target["box"])
            any_category_iou = max(any_category_iou, overlap)
            if candidate["label"] == target["label"] and overlap > same_category_iou:
                best = candidate
                same_category_iou = overlap

        lower, upper = np.asarray(target["box"])
        dimensions = upper - lower
        prediction_id = None
        ratios = None
        if best is not None:
            lower, upper = np.asarray(best["box"])
            predicted_dimensions = upper - lower
            prediction_id = best.get("id")
            ratios = [
                float(predicted / actual) if actual > 0 else None
                for predicted, actual in zip(predicted_dimensions, dimensions)
            ]

        result.append(
            {
                "reference_id": target["id"],
                "label": target["label"],
                "reference_dimensions_m": dimensions.tolist(),
                "best_same_category_iou": same_category_iou,
                "best_any_category_iou": any_category_iou,
                "prediction_id": prediction_id,
                "extent_ratio": ratios,
            }
        )

    return result


def _graph_object_matches(reference, prediction, tolerance_m, labels_to_skip):
    if not np.isfinite(tolerance_m) or tolerance_m < 0:
        raise ValueError("Object matching tolerance must be finite and nonnegative")

    skipped = set(labels_to_skip or ())
    targets = [
        n
        for n in reference.get_layer("OBJECTS").nodes
        if n.attributes.semantic_label not in skipped
    ]
    candidates = [
        n
        for n in prediction.get_layer("OBJECTS").nodes
        if n.attributes.semantic_label not in skipped
    ]
    distances = np.full((len(candidates), len(targets)), np.inf)
    for row, candidate in enumerate(candidates):
        for col, target in enumerate(targets):
            if candidate.attributes.semantic_label == target.attributes.semantic_label:
                offset = candidate.attributes.position - target.attributes.position
                distances[row, col] = np.linalg.norm(offset)

    valid = distances <= tolerance_m
    distance_scale = max(tolerance_m, 1e-12)
    unmatched_cost = min(distances.shape) + 1
    costs = np.where(valid, distances / distance_scale, unmatched_cost)
    rows, cols = linear_sum_assignment(costs)
    pairs = [(candidates[i], targets[j]) for i, j in zip(rows, cols) if valid[i, j]]
    return targets, candidates, pairs


def find_object_matches(reference, prediction, tolerance_m=0.1, labels_to_skip=None):
    """Match graph objects by category and distance, with one-to-one assignment.

    Returns prediction node IDs mapped to reference node IDs.
    """
    _, _, pairs = _graph_object_matches(
        reference, prediction, tolerance_m, labels_to_skip
    )
    return {source.id.value: target.id.value for source, target in pairs}


def score_objects(
    reference, prediction, tolerance_m=0.1, no_iou=False, labels_to_skip=None
):
    """Evaluate object positions and box overlap using one-to-one category matches.

    Precision and recall use one-to-one matches and exclude skipped categories.
    Empty predictions score zero; no reference objects produce undefined recall (None).
    """
    targets, candidates, pairs = _graph_object_matches(
        reference, prediction, tolerance_m, labels_to_skip
    )
    matches = {source.id.value: target.id.value for source, target in pairs}
    distances = []
    iou = []
    for source, target in pairs:
        first = source.attributes
        second = target.attributes
        distances.append(float(np.linalg.norm(first.position - second.position)))
        if not no_iou:
            iou.append(first.bounding_box.compute_iou(second.bounding_box))

    return {
        "precision": len(matches) / len(candidates) if candidates else 0.0,
        "recall": len(matches) / len(targets) if targets else None,
        "matches": matches,
        "distances": np.asarray(distances),
        "iou": np.asarray(iou),
    }
