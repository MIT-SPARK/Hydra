import numpy as np
import pytest
from hydra_python.evaluation import (
    assign_places,
    navmesh_support,
    object_scores,
    region_scores,
    sample_navmesh,
)
from hydra_python.evaluation.geometry import connectivity_scores
from hydra_python.evaluation.mp3d import room_label_ids


def test_room_taxonomy_does_not_depend_on_available_queries():
    labels = room_label_ids(["stairs", "bedroom", "shower"])
    reference = room_label_ids(["stairwell", "bedroom", "lobby"])
    assert labels["stairs"] == reference["stairwell"]
    assert labels["bedroom"] == reference["bedroom"]
    assert labels["shower"] != reference["lobby"]


def test_stacked_place_coverage_uses_height():
    boundary = [[0, 0], [1, 0], [1, 1], [0, 1]]
    places = [
        {"id": 1, "boundary": boundary, "height": 0},
        {"id": 2, "boundary": boundary, "height": 3},
    ]
    points = np.array([[0.5, 0.5, 0], [0.5, 0.5, 3], [0.5, 0.5, 1.5]])
    assert assign_places(points, places).tolist() == [1, 2, 0]
    assert assign_places(points, places[:1]).tolist() == [1, 0, 0]


def test_navmesh_sampling_weights_triangle_area():
    vertices = np.array(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 3], [2, 0, 3], [0, 2, 3]]
    )
    faces = np.array([[0, 1, 2], [3, 4, 5]])
    samples = sample_navmesh(vertices, faces, count=1000)
    assert samples.shape == (1000, 3)
    assert np.mean(samples[:, 2] == 3) == pytest.approx(0.8, abs=0.04)


def test_navmesh_support_distinguishes_overlapping_levels():
    vertices = np.array(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 3], [1, 0, 3], [0, 1, 3]]
    )
    faces = np.array([[0, 1, 2], [3, 4, 5]])
    points = np.array([[0.25, 0.25, 0], [0.25, 0.25, 3], [0.25, 0.25, 1.5]])
    assert navmesh_support(points, vertices, faces).tolist() == [True, True, False]


def test_duplicate_and_wrong_category_objects_are_false_positives():
    chair = {"label": 3, "box": [[0, 0, 0], [1, 1, 1]]}
    wrong = {**chair, "label": 5}
    result = object_scores([chair, chair, wrong], [chair], 0.5)
    assert result["matched"] == 1
    assert result["recall"] == 1
    assert result["precision"] == 1 / 3
    assert result["duplicate_rate"] == 1 / 3
    assert object_scores([], [chair], 0.5)["recall"] == 0


def test_object_matching_rejects_zero_iou_threshold():
    with pytest.raises(ValueError, match="threshold"):
        object_scores([], [], 0)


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


def test_floor_connectivity_distinguishes_disconnected_islands():
    levels = {1: (0, 0), 2: (0, 1), 3: (1, 0), 4: (1, 1)}
    result = connectivity_scores(levels, [(1, 2)], {(0, 0, 1), (1, 0, 1)})
    assert result["floor_connection_recall"] == 0.5
    assert result["components"] == 3


def test_region_metrics_penalize_missing_and_incorrect_labels():
    rooms = np.array([1, 1, 2, 2])
    labels = np.array([3, 3, 4, 4])
    perfect = region_scores(rooms, rooms, labels, labels)
    assert perfect["macro_iou"] == 1
    assert perfect["adjusted_rand"] == 1
    assert perfect["matched_room_iou"] == 1
    missing = region_scores(rooms, np.zeros(4, dtype=int), labels, np.zeros(4))
    assert missing["macro_iou"] == 0
    assert missing["matched_room_iou"] == 0
    assert missing["unassigned"] == 1
    wrong = region_scores(rooms, rooms, labels, labels[::-1])
    assert wrong["macro_iou"] == 0
    assert wrong["adjusted_rand"] == 1
