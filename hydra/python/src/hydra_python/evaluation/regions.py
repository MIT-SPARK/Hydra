"""Evaluation tools for Hydra scene graphs."""

import numpy as np
from scipy.optimize import linear_sum_assignment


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
    observed_pairs = np.sum(table * (table - 1)) / 2
    reference_counts = table.sum(axis=1)
    predicted_counts = table.sum(axis=0)
    reference_pairs = np.sum(reference_counts * (reference_counts - 1)) / 2
    predicted_pairs = np.sum(predicted_counts * (predicted_counts - 1)) / 2
    total_pairs = len(truth) * (len(truth) - 1) / 2
    if total_pairs:
        expected_pairs = reference_pairs * predicted_pairs / total_pairs
    else:
        expected_pairs = 0

    maximum_pairs = (reference_pairs + predicted_pairs) / 2
    if maximum_pairs == expected_pairs:
        ari = float(not missing.any())
    else:
        ari = (observed_pairs - expected_pairs) / (maximum_pairs - expected_pairs)

    combined_counts = reference_counts[:, None] + predicted_counts[None, :]
    union = combined_counts - table
    iou = table / np.maximum(union, 1)
    # Missing samples must not become matched rooms.
    iou[:, predicted_ids < 0] = 0
    rows, cols = linear_sum_assignment(-iou)
    categories = np.union1d(labels[labels > 0], semantics[semantics > 0])
    semantic_iou = []
    for label in categories:
        reference_mask = labels == label
        predicted_mask = semantics == label
        category_intersection = np.count_nonzero(reference_mask & predicted_mask)
        category_union = np.count_nonzero(reference_mask | predicted_mask)
        semantic_iou.append(category_intersection / category_union)

    return {
        "macro_iou": float(np.mean(semantic_iou)) if semantic_iou else None,
        "adjusted_rand": float(ari),
        "matched_room_iou": float(iou[rows, cols].sum() / table.shape[0]),
        "unassigned": float(missing.mean()),
    }
