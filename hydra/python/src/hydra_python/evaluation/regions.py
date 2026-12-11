"""Evaluation tools for Hydra scene graphs."""

import numpy as np
from scipy.optimize import linear_sum_assignment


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


def region_scores(reference, predicted, reference_labels, predicted_labels):
    """Score room partitions and categories, counting unassigned area as missing."""
    try:
        from sklearn.metrics import adjusted_rand_score, jaccard_score
        from sklearn.metrics.cluster import contingency_matrix
    except ImportError as error:
        raise ImportError(
            "Install hydra_python[evaluation] to score room partitions"
        ) from error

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
    predicted_ids = np.unique(prediction)
    table = contingency_matrix(truth, prediction)
    categories = np.union1d(labels[labels > 0], semantics[semantics > 0])
    # Missing samples cannot count as a perfect singleton partition.
    rand = float(adjusted_rand_score(truth, prediction))
    if missing.any() and table.shape == (len(truth), len(truth)):
        rand = 0.0

    return {
        "macro_iou": float(
            jaccard_score(
                labels, semantics, labels=categories, average="macro", zero_division=0
            )
        )
        if len(categories)
        else None,
        "adjusted_rand": rand,
        "matched_room_iou": _matched_room_iou(table, predicted_ids),
        "unassigned": float(missing.mean()),
    }
