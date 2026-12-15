import numpy as np
import pytest
from hydra_python.evaluation.config import IoUAssociation
from hydra_python.evaluation.geometry import (
    assign_places,
    connectivity_scores,
    navmesh_support,
    sample_mesh,
)
from hydra_python.evaluation.mp3d import room_label_ids
from hydra_python.evaluation.objects import Object, match_objects, object_scores
from hydra_python.evaluation.regions import region_scores


def test_query_independent_room_taxonomy():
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
    samples = sample_mesh(vertices, faces, count=1000)
    assert samples.shape == (1000, 3)
    assert np.mean(samples[:, 2] == 3) == pytest.approx(0.8, abs=0.04)


def test_navmesh_support_distinguishes_overlapping_levels():
    vertices = np.array(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 3], [1, 0, 3], [0, 1, 3]]
    )
    faces = np.array([[0, 1, 2], [3, 4, 5]])
    points = np.array([[0.25, 0.25, 0], [0.25, 0.25, 3], [0.25, 0.25, 1.5]])
    assert navmesh_support(points, vertices, faces).tolist() == [True, True, False]


def test_navmesh_support_outside_mesh():
    vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]])
    points = np.array([[2, 2, 0], [-1, -1, 0]])

    assert navmesh_support(points, vertices, [[0, 1, 2]]).tolist() == [False, False]


def test_duplicate_and_miscategorized_objects():
    chair = Object.from_box(0, 3, [[0, 0, 0], [1, 1, 1]])
    wrong = Object.from_box(1, 5, chair.box)
    result = object_scores(
        [chair, chair, wrong],
        [chair],
        match_objects([chair, chair, wrong], [chair], IoUAssociation(threshold=0.5)),
    )
    assert result.matched == 1
    assert result.recall == 1
    assert result.precision == 1 / 3
    assert result.duplicate_rate == 1 / 3
    assert (
        object_scores(
            [], [chair], match_objects([], [chair], IoUAssociation(threshold=0.5))
        ).recall
        == 0
    )


def test_floor_connectivity_distinguishes_disconnected_islands():
    levels = {1: (0, 0), 2: (0, 1), 3: (1, 0), 4: (1, 1)}
    result = connectivity_scores(levels, [(1, 2)], {(0, 0, 1), (1, 0, 1)})
    assert result["floor_connection_recall"] == 0.5
    assert result["components"] == 3


def test_missing_and_incorrect_labels():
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


def test_unassigned_singletons_are_penalized():
    rooms = np.array([1, 2])
    labels = np.array([3, 4])
    result = region_scores(
        rooms, np.zeros(2, dtype=int), labels, np.zeros(2, dtype=int)
    )
    assert result["adjusted_rand"] == 0
    assert result["matched_room_iou"] == 0


def test_surface_support_respects_mesh_geometry():
    vertices = np.array([[0, 0, 0], [1, 0, 1], [0, 1, 0]])
    points = np.array([[0.25, 0.25, 0.4], [0.25, 0.25, 0.55], [-0.05, 0.25, 0]])
    result = navmesh_support(points, vertices, [[0, 1, 2]])
    assert result.tolist() == [True, False, False]
