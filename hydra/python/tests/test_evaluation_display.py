"""Terminal summaries select useful metrics while JSON output stays complete."""

import json
from io import StringIO

from hydra_python.datasets.cli import _show_evaluation
from hydra_python.evaluation.display import print_summary
from rich.console import Console


def test_summary_selects_metrics_and_marks_undefined_errors():
    report = {
        "translation_rmse_m": None,
        "rotation_rmse_deg": 2.5,
        "matched": 4,
        "timestamps_s": [1, 2, 3, 4],
    }
    output = StringIO()
    print_summary(report, Console(file=output, width=80, color_system=None))
    text = output.getvalue()
    assert "translation_rmse_m" in text
    assert "—" in text
    assert "2.5" in text
    assert "timestamps_s" not in text


def test_json_output_preserves_the_complete_report_without_summary(capsys, tmp_path):
    report = {"matched": 2, "timestamps_s": [1.0, 2.0], "translation_rmse_m": None}
    _show_evaluation(report, tmp_path / "trajectory_metrics.json", True)
    captured = capsys.readouterr()
    assert json.loads(captured.out) == report
    assert captured.err == ""
