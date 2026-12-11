"""Read timing layouts and distinguish shutdown work from regular updates."""

from hydra_python.evaluation.timing import (
    collect_timing_info,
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
    timing = collect_timing_info(tmp_path)
    assert timing["frontend/spin"].tolist() == [[0, 1], [200000000, 3]]
    assert timing["backend/update"].tolist() == [[0, 2]]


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


def test_empty_logs_do_not_produce_rates(tmp_path):
    timing = tmp_path / "timing"
    timing.mkdir()
    (timing / "frontend_spin_timing_raw.csv").write_text("timestamp(ns),elapsed(s)\n")
    (timing / "backend_update_timing_raw.csv").touch()
    assert collect_timing_info(tmp_path) == {}
    assert processing_rates(tmp_path) == {}
