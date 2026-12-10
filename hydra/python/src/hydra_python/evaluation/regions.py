"""Evaluation tools for Hydra scene graphs."""

import numpy as np
from scipy.optimize import linear_sum_assignment


def _adjusted_rand(table, has_missing):
    observed_pairs = np.sum(table * (table - 1)) / 2
    reference_counts = table.sum(axis=1)
    predicted_counts = table.sum(axis=0)
    reference_pairs = np.sum(reference_counts * (reference_counts - 1)) / 2
    predicted_pairs = np.sum(predicted_counts * (predicted_counts - 1)) / 2
    count = int(table.sum())
    total_pairs = count * (count - 1) / 2
    if total_pairs:
        expected_pairs = reference_pairs * predicted_pairs / total_pairs
    else:
        expected_pairs = 0

    maximum_pairs = (reference_pairs + predicted_pairs) / 2
    if maximum_pairs == expected_pairs:
        return float(not has_missing)

    return float((observed_pairs - expected_pairs) / (maximum_pairs - expected_pairs))


def _matched_room_iou(table, predicted_ids):
    reference_counts = table.sum(axis=1)
    predicted_counts = table.sum(axis=0)
    combined_counts = reference_counts[:, None] + predicted_counts[None, :]
    union = combined_counts - table
    iou = table / np.maximum(union, 1)
    # Missing samples must not become matched rooms.
    iou[:, predicted_ids < 0] = 0
    rows, cols = linear_sum_assignment(-iou)
    return float(iou[rows, cols].sum() / table.shape[0])


def _mean_category_iou(reference, predicted):
    categories = np.union1d(reference[reference > 0], predicted[predicted > 0])
    scores = []
    for label in categories:
        reference_mask = reference == label
        predicted_mask = predicted == label
        intersection = np.count_nonzero(reference_mask & predicted_mask)
        union = np.count_nonzero(reference_mask | predicted_mask)
        scores.append(intersection / union)

    return float(np.mean(scores)) if scores else None


def region_scores(reference, predicted, reference_labels, predicted_labels):
    """Score room partitions and categories, counting unassigned area as missing."""
    valid = reference != 0
    truth = np.asarray(reference)[valid]
    labels = np.asarray(reference_labels)[valid]
    prediction = np.asarray(predicted)[valid].copy()
    semantics = np.asarray(predicted_labels)[valid]
    if not len(truth):
        return {
            "macro_iou": None,
            "adjusted_rand": None,
            "matched_room_iou": None,
            "unassigned": None,
        }

    missing = prediction == 0
    prediction[missing] = -np.arange(1, missing.sum() + 1)
    reference_ids, reference_indices = np.unique(truth, return_inverse=True)
    predicted_ids, predicted_indices = np.unique(prediction, return_inverse=True)
    shape = (len(reference_ids), len(predicted_ids))
    table = np.zeros(shape, dtype=np.int64)
    np.add.at(table, (reference_indices, predicted_indices), 1)
    return {
        "macro_iou": _mean_category_iou(labels, semantics),
        "adjusted_rand": _adjusted_rand(table, missing.any()),
        "matched_room_iou": _matched_room_iou(table, predicted_ids),
        "unassigned": float(missing.mean()),
    }
