"""Habitat coordinate conventions and supplied or sampled trajectories."""

import numpy as np
from hydra_python.datasets.readers.habitat import optical_pose, sample_path
from hydra_python.datasets.types import SceneSpec
from hydra_python.simulators.habitat import LabelConverter


def test_habitat_optical_convention():
    pose = np.eye(4)
    pose[:3, 3] = [1, 2, 3]
    converted = optical_pose(pose)
    assert np.allclose(converted[:3, 3], [1, -3, 2])
    assert np.allclose(converted[:3, :3] @ [0, 0, 1], [0, 1, 0])
    assert np.allclose(converted[:3, :3] @ [0, -1, 0], [0, 0, 1])


def test_path_sampling_respects_distance_and_frame_budgets():
    path = np.array([[0.0, 0, 0], [3.0, 0, 0]])
    poses, distance = sample_path(path, max_distance_m=0.3)
    positions = np.array(poses)[:, :3, 3]
    assert len(poses) == 3
    assert np.isclose(positions[-1, 0], 0.3)
    assert np.isclose(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum(), 0.3)
    assert np.isclose(distance, 0.3)
    poses, _ = sample_path(path, max_frames=1)
    assert len(poses) == 1


def test_hovsg_import_keeps_absolute_sensor_pose_order(tmp_path):
    from hydra_python.datasets.readers.habitat import resolve_trajectories

    poses = np.repeat(np.eye(4)[None, ...], 2, axis=0)
    poses[0, :3, 3], poses[1, :3, 3] = [1.0, 2.0, 3.0], [4.0, 5.0, 6.0]
    path = tmp_path / "poses.txt"
    np.savetxt(path, poses.reshape(2, 16), delimiter="\t")
    scene = SceneSpec(
        "hm3d",
        str(tmp_path),
        "scene",
        options={"trajectory": {"type": "hovsg", "poses": str(path)}},
    )
    resolved = next(resolve_trajectories(scene))
    assert np.array_equal(resolved.options["resolved_trajectory"], poses)


def test_instance_mapping_preserves_large_ids_and_unknown_labels():
    converter = LabelConverter.from_mapping({2: 40000})
    labels = np.array([[-1, 0, 2, 3]], dtype=np.int32)
    assert np.array_equal(converter(labels), [[0, 0, 40000, 0]])
