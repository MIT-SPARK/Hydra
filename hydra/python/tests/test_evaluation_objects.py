"""Object box associations, overlap quality, and graph-object scores."""

import numpy as np
import pytest
import spark_dsg
from hydra_python.evaluation import (
    CentroidAssociation,
    IoUAssociation,
    Object,
    graph_objects,
    match_objects,
)
from hydra_python.evaluation.objects import (
    object_box_diagnostics,
    object_scores,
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

    predictions = graph_objects(prediction)
    targets = graph_objects(reference)
    matches = match_objects(predictions, targets, CentroidAssociation(threshold=0.1))
    result = object_scores(predictions, targets, matches)
    assert result.matched == 1
    assert result.precision == 0.5
    assert result.recall == 1
    assert result.localization_error_m == 0


def test_box_diagnostics_distinguish_category_errors_from_missing_extent():
    reference = [Object.from_box(7, 3, [[0, 0, 0], [1, 1, 1]])]
    predictions = [
        Object.from_box(10, 3, [[0, 0, 0], [1, 1, 0.1]]),
        Object.from_box(11, 4, [[0, 0, 0], [1, 1, 1]]),
    ]
    result = object_box_diagnostics(predictions, reference)[0]
    assert result["reference_id"] == 7
    assert result["prediction_id"] == 10
    assert result["best_same_category_iou"] == pytest.approx(0.1)
    assert result["best_any_category_iou"] == 1
    assert result["extent_ratio"] == [1, 1, 0.1]


def test_box_diagnostics_leave_unmatched_extent_undefined():
    reference = [Object.from_box(7, 3, [[0, 0, 0], [1, 1, 1]])]
    missing = object_box_diagnostics([], reference)[0]
    assert missing["prediction_id"] is None
    assert missing["extent_ratio"] is None
    assert missing["best_same_category_iou"] == 0


def test_loose_associations_separate_detection_from_mean_overlap():
    reference = [
        Object.from_box(0, 3, [[0, 0, 0], [1, 1, 1]]),
        Object.from_box(0, 3, [[2, 0, 0], [3, 1, 1]]),
        Object.from_box(0, 3, [[4, 0, 0], [5, 1, 1]]),
    ]
    predictions = [
        Object.from_box(0, 3, [[0, 0, 0], [0.2, 1, 1]]),
        Object.from_box(0, 3, [[0, 0, 0], [0.1, 1, 1]]),
        Object.from_box(0, 3, [[2, 0, 0], [2.5, 1, 1]]),
        Object.from_box(0, 4, reference[2].box),
    ]
    result = object_scores(
        predictions,
        reference,
        match_objects(predictions, reference, IoUAssociation(threshold=0.1)),
    )
    assert result.matched == 2
    assert result.f1 == pytest.approx(4 / 7)
    assert result.mean_iou == pytest.approx(0.35)
    assert result.duplicate_rate == 0.25
    assert (
        object_scores(
            [], reference, match_objects([], reference, IoUAssociation(threshold=0.1))
        ).mean_iou
        is None
    )


def test_associations_prioritize_detecting_both_objects_over_one_high_overlap():
    reference = [
        Object.from_box(0, 3, [[0, 0, 0], [1, 1, 1]]),
        Object.from_box(0, 3, [[1, 0, 0], [2, 1, 1]]),
    ]
    predictions = [
        Object.from_box(0, 3, [[0, 0, 0], [1.25, 1, 1]]),
        Object.from_box(0, 3, [[0, 0, 0], [0.2, 1, 1]]),
    ]
    result = object_scores(
        predictions,
        reference,
        match_objects(predictions, reference, IoUAssociation(threshold=0.1)),
    )
    assert result.f1 == 1
    assert result.mean_iou == pytest.approx((0.125 + 0.2) / 2)


def test_centroid_presence_is_independent_of_box_quality():
    reference = [Object.from_box(1, 3, [[0, 0, 0], [1, 1, 1]])]
    prediction = [Object.from_box(2, 3, [[0.49, 0.49, 0.49], [0.51, 0.51, 0.51]])]
    matches = match_objects(prediction, reference, CentroidAssociation(threshold=0.1))
    scores = object_scores(prediction, reference, matches)
    assert scores.f1 == 1
    assert scores.mean_iou == pytest.approx(0.000008)
    assert match_objects(prediction, reference).pairs == []


def test_missing_reference_has_undefined_recall_and_f1():
    predictions = [Object.from_box(2, 3, [[0, 0, 0], [1, 1, 1]])]
    scores = object_scores(predictions, [], match_objects(predictions, []))
    assert scores.precision == 0
    assert scores.recall is None
    assert scores.f1 is None


def test_centroid_assignment_prefers_two_detections_to_one_closer_pair():
    reference = [
        Object.from_box(1, 3, [[-0.01, 0, 0], [0.01, 1, 1]]),
        Object.from_box(2, 3, [[0.17, 0, 0], [0.19, 1, 1]]),
    ]
    predictions = [
        Object.from_box(3, 3, [[0.08, 0, 0], [0.1, 1, 1]]),
        Object.from_box(4, 3, [[-0.1, 0, 0], [-0.08, 1, 1]]),
    ]
    matches = match_objects(predictions, reference, CentroidAssociation(threshold=0.1))
    assert matches.pairs == [(0, 1), (1, 0)]
    assert object_scores(predictions, reference, matches).f1 == 1
