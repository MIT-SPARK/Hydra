"""Evaluation settings survive task planning and remain local to each recorder."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
from hydra_python.datasets.runner import process
from hydra_python.datasets.tasks import plan, read_task
from hydra_python.datasets.types import Frame
from hydra_python.evaluation.config import EvaluationConfig
from hydra_python.evaluation.observations import Observations


def test_planning_normalizes_evaluation_before_hashing(tmp_path):
    (tmp_path / "scene").mkdir()
    (tmp_path / "scene/scene.json").write_text("{}")
    config = {
        "datasets": [{"type": "prepared", "root": str(tmp_path)}],
        "evaluation": {},
    }
    defaults = next(plan(config))
    config["evaluation"] = EvaluationConfig().model_dump()
    explicit = next(plan(config))
    assert explicit["task_id"] == defaults["task_id"]
    manifest = tmp_path / "tasks.jsonl"
    manifest.write_text(json.dumps(explicit) + "\n")
    assert read_task(manifest, 0)["evaluation"] == explicit["evaluation"]
    config["evaluation"]["object_association"] = {
        "method": "centroid",
        "threshold": 0.5,
    }
    assert next(plan(config))["task_id"] != explicit["task_id"]


def test_invalid_config_prevents_startup_artifacts(tmp_path):
    with pytest.raises(ValueError, match="object_stride"):
        process({"evaluation": {"object_stride": 0}}, tmp_path)

    assert list(tmp_path.iterdir()) == []


def test_sequential_recorders_keep_independent_settings(tmp_path):
    camera = SimpleNamespace(
        width=1, height=1, fx=1, fy=1, cx=0, cy=0, min_range=0.1, max_range=3
    )
    frame = Frame(
        "0",
        0,
        np.eye(4),
        np.zeros((1, 1, 3), dtype=np.uint8),
        np.ones((1, 1)),
        np.ones((1, 1), dtype=int),
        np.ones((1, 1), dtype=int),
    )
    first = Observations(camera, EvaluationConfig(object_bounds=True))
    second = Observations(camera, EvaluationConfig(object_surface_resolution=0.02))
    first.add(frame)
    second.add(frame)
    first.add(frame)
    bounds = tmp_path / "bounds"
    surfaces = tmp_path / "surfaces"
    bounds.mkdir()
    surfaces.mkdir()
    first.save(bounds)
    second.save(surfaces)
    assert json.loads((bounds / "observed_objects.json").read_text()) == {
        "1": [[0, 0, 1], [0, 0, 1]]
    }
    assert not (bounds / "object_surfaces.npz").exists()
    assert (surfaces / "object_surfaces.npz").exists()
    assert not (surfaces / "observed_objects.json").exists()


def test_pipeline_merge_respects_file_order(tmp_path):
    (tmp_path / "scene").mkdir()
    (tmp_path / "scene/scene.json").write_text("{}")
    first = tmp_path / "first.yaml"
    second = tmp_path / "second.yaml"
    first.write_text(
        "paths: [first]\nbackend: {flag: true, nested: {weight: 1}}\n"
        "mode: {type: first}\noverride: false\n"
    )
    second.write_text(
        "paths: [second]\nbackend: {nested: {weight: 2}}\n"
        "mode: second\noverride: {enabled: true}\n"
    )
    config = {
        "datasets": [{"type": "prepared", "root": str(tmp_path)}],
        "hydra": [str(first), str(second)],
    }
    task = next(plan(config))
    assert task["hydra"] == {
        "paths": ["second"],
        "backend": {"flag": True, "nested": {"weight": 2}},
        "mode": "second",
        "override": {"enabled": True},
    }
