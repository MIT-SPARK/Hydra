"""Category-aware object associations and detection/geometry metrics."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

from hydra_python.evaluation.config import Association, IoUAssociation


@dataclass
class Object:
    """An object centroid and axis-aligned min/max bounds, in world meters."""

    id: int
    label: int
    box: np.ndarray
    centroid: np.ndarray

    @classmethod
    def from_box(cls, id, label, box):
        """Create an object using the midpoint of its min/max bounds as centroid."""
        box = np.asarray(box, dtype=float)
        return cls(id, label, box, box.mean(axis=0))


@dataclass
class Associations:
    """One-to-one (prediction, reference) indices and unmatched duplicate count."""

    pairs: list[tuple[int, int]]
    duplicates: int


@dataclass
class DetectionMetrics:
    predicted: int
    reference: int
    matched: int
    precision: float
    recall: float | None
    f1: float | None
    mean_iou: float | None
    localization_error_m: float | None
    duplicate_rate: float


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


def match_objects(predictions, reference, association: Association | None = None):
    """Maximize category-compatible matches, then optimize their IoU or distance."""
    association = association if association is not None else IoUAssociation()
    shape = (len(predictions), len(reference))
    if not all(shape):
        return Associations([], 0)

    categories = np.equal.outer(
        [obj.label for obj in predictions], [obj.label for obj in reference]
    )
    if association.method == "centroid":
        distances = cdist(
            [obj.centroid for obj in predictions], [obj.centroid for obj in reference]
        )
        valid = categories & (distances <= association.threshold)
        quality = 1 - np.minimum(distances / association.threshold, 1)
    else:
        quality = np.array(
            [
                [box_iou(obj.box, target.box) for target in reference]
                for obj in predictions
            ]
        )
        valid = categories & (quality >= association.threshold)

    rewards = valid * (min(shape) + 1 + quality)
    rows, cols = linear_sum_assignment(rewards, maximize=True)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if valid[i, j]]
    matched = {i for i, _ in pairs}
    duplicates = sum(
        bool(valid[i].any()) for i in range(len(predictions)) if i not in matched
    )
    return Associations(pairs, duplicates)


def object_scores(predictions, reference, matches):
    """Score presence and geometry using an already selected association."""
    count = len(matches.pairs)
    precision = count / len(predictions) if predictions else 0.0
    recall = count / len(reference) if reference else None
    f1 = 2 * count / (len(predictions) + len(reference)) if reference else None
    overlaps = [box_iou(predictions[i].box, reference[j].box) for i, j in matches.pairs]
    distances = [
        np.linalg.norm(predictions[i].centroid - reference[j].centroid)
        for i, j in matches.pairs
    ]
    return DetectionMetrics(
        len(predictions),
        len(reference),
        count,
        precision,
        recall,
        f1,
        float(np.mean(overlaps)) if overlaps else None,
        float(np.mean(distances)) if distances else None,
        matches.duplicates / len(predictions) if predictions else 0.0,
    )


def graph_objects(graph):
    """Read graph node centroids and world-frame axis-aligned box envelopes."""
    result = []
    for node in graph.get_layer("OBJECTS").nodes:
        corners = np.asarray(node.attributes.bounding_box.corners())
        result.append(
            Object(
                node.id.value,
                node.attributes.semantic_label,
                np.array([corners.min(axis=0), corners.max(axis=0)]),
                np.asarray(node.attributes.position),
            )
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
            overlap = box_iou(candidate.box, target.box)
            any_category_iou = max(any_category_iou, overlap)
            if candidate.label == target.label and overlap > same_category_iou:
                best = candidate
                same_category_iou = overlap

        lower, upper = np.asarray(target.box)
        dimensions = upper - lower
        prediction_id = None
        ratios = None
        if best is not None:
            lower, upper = np.asarray(best.box)
            predicted_dimensions = upper - lower
            prediction_id = best.id
            ratios = [
                float(predicted / actual) if actual > 0 else None
                for predicted, actual in zip(predicted_dimensions, dimensions)
            ]

        result.append(
            {
                "reference_id": target.id,
                "label": target.label,
                "reference_dimensions_m": dimensions.tolist(),
                "best_same_category_iou": same_category_iou,
                "best_any_category_iou": any_category_iou,
                "prediction_id": prediction_id,
                "extent_ratio": ratios,
            }
        )

    return result
