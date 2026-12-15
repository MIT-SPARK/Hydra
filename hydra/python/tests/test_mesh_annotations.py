"""Projected annotations retain identities and reject unsupported depth."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
from hydra_python.datasets.readers.mesh_annotations import MeshAnnotations
from hydra_python.datasets.types import Frame


def test_projected_mesh_identities(tmp_path):
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    mesh = trimesh.Trimesh(
        vertices=[[2, 0, 1], [3, 0, 1], [2, 1, 1]], faces=[[0, 1, 2]], process=False
    )
    mesh.export(tmp_path / "labels.instances.annotated.v2.ply")
    (tmp_path / "mesh.refined.0.010000.segs.v2.json").write_text(
        json.dumps({"segIndices": [10, 20, 10]})
    )
    (tmp_path / "semseg.v2.json").write_text(
        json.dumps(
            {
                "segGroups": [
                    {"id": 7, "label": "chair", "segments": [10]},
                    {"id": 9, "label": "table", "segments": [20]},
                ]
            }
        )
    )
    camera = SimpleNamespace(width=4, height=1, fx=1, fy=1, cx=0, cy=0)
    annotations = MeshAnnotations(tmp_path, camera, {"chair": 3, "table": 5})
    pose = np.eye(4)
    pose[0, 3] = 2
    frame = Frame(
        "0", 0, pose, np.zeros((1, 4, 3), np.uint8), np.array([[1.02, 1, 1, 0]])
    )
    labels, instances = annotations.project(frame)
    np.testing.assert_array_equal(labels, [[3, 5, 0, 0]])
    np.testing.assert_array_equal(instances, [[7, 9, 0, 0]])
