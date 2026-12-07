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
    _, a = np.unique(truth, return_inverse=True)
    _, b = np.unique(prediction, return_inverse=True)
    table = np.zeros((a.max() + 1, b.max() + 1), dtype=np.int64)
    np.add.at(table, (a, b), 1)
    observed = np.sum(table * (table - 1)) / 2
    rows = table.sum(axis=1)
    cols = table.sum(axis=0)
    row_pairs = np.sum(rows * (rows - 1)) / 2
    col_pairs = np.sum(cols * (cols - 1)) / 2
    total = len(truth) * (len(truth) - 1) / 2
    expected = row_pairs * col_pairs / total if total else 0
    maximum = (row_pairs + col_pairs) / 2
    ari = (
        (observed - expected) / (maximum - expected)
        if maximum != expected
        else float(not missing.any())
    )
    union = table.sum(axis=1)[:, None] + table.sum(axis=0)[None, :] - table
    iou = table / np.maximum(union, 1)
    # Missing samples must not become matched rooms.
    room_ids = np.unique(prediction)
    iou[:, room_ids < 0] = 0
    rows, cols = linear_sum_assignment(-iou)
    categories = np.union1d(labels[labels > 0], semantics[semantics > 0])
    semantic_iou = [
        np.sum((labels == label) & (semantics == label))
        / np.sum((labels == label) | (semantics == label))
        for label in categories
    ]
    return {
        "macro_iou": float(np.mean(semantic_iou)) if semantic_iou else None,
        "adjusted_rand": float(ari),
        "matched_room_iou": float(iou[rows, cols].sum() / table.shape[0]),
        "unassigned": float(missing.mean()),
    }
