"""Regression checks for the benchmark metrics, not algorithm accuracy."""

import importlib.util
from pathlib import Path

import pytest

_PATH = Path(__file__).resolve().parents[1] / "metrics.py"
_SPEC = importlib.util.spec_from_file_location("metrics", _PATH)
benchmark = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(benchmark)


def scene():
    return dict(
        ids=[10, 20],
        edges=[],
        geometry=[
            dict(floor=0, room=1, points=[[0, 0, 0]]),
            dict(floor=1, room=2, points=[[0, 0, 0]]),
        ],
        rooms=[
            dict(id=1, floor=0, label=0, points=[[0, 0, 0], [1, 0, 0]]),
            dict(id=2, floor=1, label=1, points=[[0, 0, 0]]),
        ],
    )


def test_sparse_coverage_does_not_hide_unmapped_ground_truth():
    result = dict(
        clusters=[dict(nodes=[10], label=0)],
        runtime_ms=1,
    )
    metrics = benchmark.evaluate(scene(), result)
    assert metrics["precision"] == 1
    # Half of floor 0's room, and none of the identically located floor 1 room.
    assert metrics["recall"] == pytest.approx(0.25)
    assert metrics["floor_point_coverage"] == 0.75


def test_empty_predictions_are_counted_as_failures():
    metrics = benchmark.evaluate(scene(), dict(clusters=[], runtime_ms=1))
    assert metrics["f1"] == 0


def test_regions_crossing_floors_are_rejected():
    with pytest.raises(ValueError, match="crosses floors"):
        benchmark.evaluate(
            scene(), dict(clusters=[dict(nodes=[10, 20], label=0)], runtime_ms=1)
        )


def test_cross_floor_regions_use_mean_height_without_splitting_the_prediction():
    data = scene()
    data["positions"] = [[0, 0, 0], [0, 0, 2]]
    data["metadata"] = dict(floor_bounds=[-1, 1, 3])
    result = dict(
        clusters=[dict(nodes=[10, 20], label=0)],
        runtime_ms=1,
    )
    metrics = benchmark.evaluate(data, result)
    assert metrics["cross_floor_regions"] == 1
    assert metrics["regions"] == 1
    assert metrics["precision"] == 1
    assert metrics["recall"] == 0.5


def test_geometry_cache_does_not_cache_the_predicted_label():
    data = scene()
    workspace = benchmark.prepare_evaluation(data)
    prediction = dict(
        clusters=[dict(nodes=[10], label=0)],
        runtime_ms=1,
    )
    correct = benchmark.evaluate(data, prediction, workspace)
    prediction["clusters"][0]["label"] = 1
    incorrect = benchmark.evaluate(data, prediction, workspace)
    assert correct["precision"] == incorrect["precision"] == 1
    assert correct["recall"] == incorrect["recall"] == 0.25
    assert correct["place_semantic_accuracy"] == 0.5
    assert incorrect["place_semantic_accuracy"] == 0
