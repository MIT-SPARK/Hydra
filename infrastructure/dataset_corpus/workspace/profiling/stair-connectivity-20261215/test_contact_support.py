import numpy as np
import trimesh
from contact_support import _supported_points


def _gap_mesh(gap):
    vertices = np.array(
        [
            [-1, -1, 0],
            [-gap / 2, -1, 0],
            [-gap / 2, 1, 0],
            [-1, 1, 0],
            [gap / 2, -1, 0],
            [1, -1, 0],
            [1, 1, 0],
            [gap / 2, 1, 0],
        ]
    )
    faces = np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])
    return trimesh.Trimesh(vertices=vertices, faces=faces, process=False)


def test_small_contact_gap():
    mesh = _gap_mesh(0.02)
    points = np.array([[0, 0, 0]])
    assert _supported_points(mesh, mesh.vertices, mesh.faces, points, 0.0).tolist() == [
        False
    ]
    assert _supported_points(
        mesh, mesh.vertices, mesh.faces, points, 0.05
    ).tolist() == [True]


def test_large_contact_gap():
    mesh = _gap_mesh(0.2)
    points = np.array([[0, 0, 0]])
    assert _supported_points(
        mesh, mesh.vertices, mesh.faces, points, 0.05
    ).tolist() == [False]
