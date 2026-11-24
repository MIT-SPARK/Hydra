"""Check held-out selection and cache invalidation in the academic runner."""

import importlib.util
import json
import os
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
spec = importlib.util.spec_from_file_location("benchmark", ROOT / "benchmark.py")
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


@pytest.mark.skipif(
    not os.environ.get("HYDRA_REGION_BENCHMARK"),
    reason="Set HYDRA_REGION_BENCHMARK for native pipeline checks",
)
def test_cached_predictions_receive_current_metrics(tmp_path):
    data = dict(
        ids=[1],
        edges=[],
        embeddings=[[1, 0]],
        kappas=[1],
        queries=[[1, 0], [0, 1]],
        names=["office", "hallway"],
        metadata={},
        geometry=[dict(floor=0, room=1, points=[[0, 0, 0]])],
        rooms=[dict(id=1, floor=0, label=0, points=[[0, 0, 0]])],
    )
    (tmp_path / "inputs").mkdir()
    (tmp_path / "inputs/review.json").write_text(json.dumps(data))
    settings = dict(
        output=str(tmp_path),
        executable=os.environ["HYDRA_REGION_BENCHMARK"],
        min_region_nodes=1,
        repeats=1,
        cases={"vmf": {"clustering": {"type": "VmfClustering"}}},
    )
    benchmark.run(settings, ["review"])
    path = tmp_path / "comparison/results.json"
    report = json.loads(path.read_text())
    assert report["records"]["review"]["vmf"]["f1"] == 1
    report["records"]["review"]["vmf"]["f1"] = 0
    path.write_text(json.dumps(report))
    benchmark.run(settings, ["review"])
    assert json.loads(path.read_text())["records"]["review"]["vmf"]["f1"] == 1
