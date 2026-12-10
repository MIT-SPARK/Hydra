import json
from types import SimpleNamespace

import numpy as np
from hydra_python.datasets.types import Frame
from hydra_python.evaluation.config import EvaluationConfig
from hydra_python.evaluation.observations import Observations


def test_observed_object_bounds_keep_identities_and_transform_depth(tmp_path):
    camera = SimpleNamespace(
        width=2, height=1, fx=1, fy=1, cx=0, cy=0, min_range=0.1, max_range=3
    )
    observations = Observations(
        camera, EvaluationConfig(object_bounds=True, object_stride=1)
    )
    pose = np.eye(4)
    pose[0, 3] = 10
    frame = Frame(
        "first",
        0,
        pose,
        np.zeros((1, 2, 3), dtype=np.uint8),
        np.array([[1.0, 1.0]]),
        np.zeros((1, 2), dtype=np.int32),
        np.array([[1, 2]], dtype=np.int32),
    )
    observations.add(frame)
    frame.depth = np.array([[2.0, 1.0]])
    observations.add(frame)
    observations.save(tmp_path)
    result = json.loads((tmp_path / "observed_objects.json").read_text())
    assert result["1"] == [[10, 0, 1], [10, 0, 2]]
    assert result["2"] == [[11, 0, 1], [11, 0, 1]]
    assert "0" not in result


def test_object_geometry_preserves_identity_without_assuming_label_mapping(tmp_path):
    camera = SimpleNamespace(
        width=2, height=1, fx=1, fy=1, cx=0, cy=0, min_range=0.1, max_range=3
    )
    observations = Observations(
        camera,
        EvaluationConfig(
            object_surface_resolution=0.02, object_bounds=True, object_stride=1
        ),
    )
    pose = np.eye(4)
    pose[0, 3] = -10
    frame = Frame(
        "first",
        0,
        pose,
        np.zeros((1, 2, 3), dtype=np.uint8),
        np.array([[1.0, 1.0]]),
        np.array([[3, 4]], dtype=np.int32),
        np.array([[1, 2]], dtype=np.int32),
    )
    observations.add(frame)
    observations.add(frame)
    observations.save(tmp_path)
    with np.load(tmp_path / "object_surfaces.npz") as surfaces:
        assert sorted(surfaces.files) == ["1", "2"]
        assert surfaces["1"].shape == (1, 3)
        np.testing.assert_allclose(surfaces["1"], [[-9.99, 0.01, 1.01]], atol=1e-5)
        np.testing.assert_allclose(surfaces["2"], [[-8.99, 0.01, 1.01]], atol=1e-5)

    bounds = json.loads((tmp_path / "observed_objects.json").read_text())
    assert bounds == {"1": [[-10, 0, 1], [-10, 0, 1]], "2": [[-9, 0, 1], [-9, 0, 1]]}
