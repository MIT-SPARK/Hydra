"""Object associations through the scene-graph API."""

import numpy as np
import pytest
import spark_dsg
from hydra_python.evaluation.objects import object_box_diagnostics, score_objects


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
