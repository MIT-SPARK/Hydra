"""Check held-out selection in the optional clustering driver."""

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("benchmark", ROOT / "region_benchmark.py")
benchmark = importlib.util.module_from_spec(spec)
spec.loader.exec_module(benchmark)


def test_selection_uses_only_other_scenes():
    good = dict(f1=1, place_semantic_accuracy=1, runtime_ms=1)
    bad = dict(f1=0, place_semantic_accuracy=0, runtime_ms=1)
    rows = {"first": {"a": good, "b": bad}, "second": {"a": bad, "b": good}}
    result = benchmark.select_leave_one_out(rows, ["a", "b"])
    assert result["first"]["case"] == "b"
    assert result["first"]["metrics"]["f1"] == 0
    assert result["second"]["case"] == "a"
