"""Read timing layouts and distinguish shutdown work from regular updates."""

import numpy as np
from hydra_python.evaluation.timing import (
    collect_timing_info,
    compute_timing_statistics,
    processing_rates,
)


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


def test_duplicate_shutdown_stamp_preserves_last_regular_update(tmp_path):
    timing = tmp_path / "timing"
    timing.mkdir()
    (timing / "frontend_spin_timing_raw.csv").write_text(
        "timestamp(ns),elapsed(s)\n0,0.01\n200000000,0.01\n300000000,0.01\n300000000,0.01\n"
    )
    rate = processing_rates(tmp_path, exclude_final_update=True)["frontend/spin"]
    assert rate["max_hz"] == 10
