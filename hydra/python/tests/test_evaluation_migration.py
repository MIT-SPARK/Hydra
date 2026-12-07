"""Behavioral contracts moved from the standalone odsg evaluation tools."""

import numpy as np
import spark_dsg
from hydra_python.evaluation import (
    collect_timing_info,
    compute_timing_statistics,
    processing_rates,
    score_objects,
)
from hydra_python.evaluation.mp3d import ROOM_NAME_MAP


def test_legacy_and_current_timing_layouts(tmp_path):
    legacy = tmp_path / "frontend"
    legacy.mkdir()
    (legacy / "spin_timing_raw.csv").write_text(
        "timestamp(ns),elapsed(s)\n0,1\n200000000,3\n"
    )
    current = tmp_path / "timing"
    current.mkdir()
    (current / "backend_update_timing_raw.csv").write_text(
        "timestamp(ns),elapsed(s)\n0,2\n"
    )
    timing = collect_timing_info(tmp_path, include_stamps=True)
    assert timing["frontend/spin"].tolist() == [[0, 1], [200000000, 3]]
    assert timing["backend/update"].tolist() == [[0, 2]]
    means, stddevs = compute_timing_statistics(
        timing, ["frontend/spin", "backend/update", "missing"]
    )
    np.testing.assert_allclose(means[0, :2], [2, 2])
    np.testing.assert_allclose(stddevs[0, :2], [1, 0])
    assert np.isnan(means[0, 2])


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


def test_mp3d_room_vocabulary_retains_legacy_codes():
    assert ROOM_NAME_MAP["s"] == "stairwell"
    assert ROOM_NAME_MAP["B"] == "bar"
    assert ROOM_NAME_MAP["S"] == "spa"


def test_terminal_flush_is_separate_from_regular_graph_rates(tmp_path):
    timing = tmp_path / "timing"
    timing.mkdir()
    (timing / "frontend_spin_timing_raw.csv").write_text(
        "timestamp(ns),elapsed(s)\n0,0.01\n200000000,0.01\n300000000,0.01\n"
    )
    rate = processing_rates(tmp_path, exclude_final_update=True)["frontend/spin"]
    assert rate["count"] == 3
    assert rate["max_hz"] == 5
    assert rate["max_including_final_hz"] == 10
