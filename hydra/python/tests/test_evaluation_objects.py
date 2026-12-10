"""Object box associations, overlap quality, and graph-object scores."""

import numpy as np
import pytest
import spark_dsg
from hydra_python.evaluation.objects import (
    object_box_diagnostics,
    object_scores,
    score_objects,
)


def test_graph_object_matching_rejects_duplicate_predictions():
    reference = spark_dsg.SceneGraph()
    prediction = spark_dsg.SceneGraph()
    for graph, ids in ((reference, [0]), (prediction, [1, 2])):
        for index in ids:
            attrs = spark_dsg.ObjectNodeAttributes()
            attrs.position = np.array([1.0, 2.0, 3.0])
            attrs.semantic_label = 3
            graph.add_node(
                spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", index), attrs
            )

    result = score_objects(reference, prediction, no_iou=True)
    assert len(result["matches"]) == 1
    assert result["precision"] == 0.5
    assert result["recall"] == 1
    assert result["distances"].tolist() == [0]


def test_box_diagnostics_distinguish_category_errors_from_missing_extent():
    reference = [{"id": 7, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]}]
    predictions = [
        {"id": 10, "label": 3, "box": [[0, 0, 0], [1, 1, 0.1]]},
        {"id": 11, "label": 4, "box": [[0, 0, 0], [1, 1, 1]]},
    ]
    result = object_box_diagnostics(predictions, reference)[0]
    assert result["reference_id"] == 7
    assert result["prediction_id"] == 10
    assert result["best_same_category_iou"] == pytest.approx(0.1)
    assert result["best_any_category_iou"] == 1
    assert result["extent_ratio"] == [1, 1, 0.1]


def test_box_diagnostics_leave_unmatched_extent_undefined():
    reference = [{"id": 7, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]}]
    missing = object_box_diagnostics([], reference)[0]
    assert missing["prediction_id"] is None
    assert missing["extent_ratio"] is None
    assert missing["best_same_category_iou"] == 0


def test_loose_associations_separate_detection_from_mean_overlap():
    reference = [
        {"label": 3, "box": [[0, 0, 0], [1, 1, 1]]},
        {"label": 3, "box": [[2, 0, 0], [3, 1, 1]]},
        {"label": 3, "box": [[4, 0, 0], [5, 1, 1]]},
    ]
    predictions = [
        {"label": 3, "box": [[0, 0, 0], [0.2, 1, 1]]},
        {"label": 3, "box": [[0, 0, 0], [0.1, 1, 1]]},
        {"label": 3, "box": [[2, 0, 0], [2.5, 1, 1]]},
        {"label": 4, "box": reference[2]["box"]},
    ]
    result = object_scores(predictions, reference, 0.1)
    assert result["matched"] == 2
    assert result["f1"] == pytest.approx(4 / 7)
    assert result["mean_iou"] == pytest.approx(0.35)
    assert result["duplicate_rate"] == 0.25
    assert object_scores([], reference, 0.1)["mean_iou"] is None


def test_associations_prioritize_detecting_both_objects_over_one_high_overlap():
    reference = [
        {"label": 3, "box": [[0, 0, 0], [1, 1, 1]]},
        {"label": 3, "box": [[1, 0, 0], [2, 1, 1]]},
    ]
    predictions = [
        {"label": 3, "box": [[0, 0, 0], [1.25, 1, 1]]},
        {"label": 3, "box": [[0, 0, 0], [0.2, 1, 1]]},
    ]
    result = object_scores(predictions, reference, 0.1)
    assert result["f1"] == 1
    assert result["mean_iou"] == pytest.approx((0.125 + 0.2) / 2)
