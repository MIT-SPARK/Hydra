"""Habitat coordinate conventions and supplied or sampled trajectories."""

from types import SimpleNamespace

import hydra_python as hydra
import hydra_python.datasets.readers.habitat as habitat_reader
import numpy as np
from hydra_python.datasets.readers.habitat import optical_pose, sample_path
from hydra_python.datasets.types import SceneSpec
from hydra_python.simulators.habitat import LabelConverter


def test_habitat_depth_source_is_local_to_each_reader(monkeypatch, tmp_path):
    def create_interface(_scene, *, depth_source, **_settings):
        return SimpleNamespace(
            sensor={"fx": 1, "fy": 1, "cx": 0, "cy": 0, "width": 2, "height": 2},
            rgb=np.zeros((2, 2, 3), dtype=np.uint8),
            depth=np.full((2, 2), 2 if depth_source == "semantic" else 1),
            labels=np.full((2, 2), 3),
            instances=np.array([[2, -1], [-1, 2]]),
            set_sensor_pose=lambda _pose: None,
            close=lambda: None,
        )

    monkeypatch.setattr(habitat_reader, "HabitatInterface", create_interface)
    monkeypatch.setattr(
        hydra, "make_camera", lambda **config: SimpleNamespace(**config), raising=False
    )
    scene = SceneSpec(
        "mp3d",
        str(tmp_path),
        "scene",
        options={
            "mesh": str(tmp_path / "scene.glb"),
            "dataset_config": str(tmp_path / "dataset.json"),
            "resolved_trajectory": [np.eye(4).tolist()],
        },
    )
    rendered = habitat_reader.HabitatReader(scene)
    scene.options["depth_source"] = "semantic"
    semantic = habitat_reader.HabitatReader(scene)
    try:
        assert np.all(next(iter(rendered)).depth == 1)
        frame = next(iter(semantic))
        assert np.all(frame.depth == 2)
        np.testing.assert_array_equal(frame.instances, [[3, 0], [0, 3]])
        assert np.all(next(iter(rendered)).depth == 1)
    finally:
        rendered.close()
        semantic.close()


def test_annotation_consistency_rejects_conflicting_masks_and_preserves_depth(
    monkeypatch, tmp_path
):
    depth = np.array([[1.0, 2.0], [1.0, 2.0]], dtype=np.float32)
    interface = SimpleNamespace(
        sensor={"fx": 1, "fy": 1, "cx": 0, "cy": 0, "width": 2, "height": 2},
        rgb=np.zeros((2, 2, 3), dtype=np.uint8),
        depth=depth,
        semantic_depth=np.array([[1.0, 1.0], [1.0, 2.0]]),
        labels=np.full((2, 2), 3),
        instances=np.full((2, 2), 2),
        set_sensor_pose=lambda _pose: None,
        close=lambda: None,
    )
    monkeypatch.setattr(
        habitat_reader, "HabitatInterface", lambda *_args, **_kwargs: interface
    )
    monkeypatch.setattr(
        hydra, "make_camera", lambda **config: SimpleNamespace(**config), raising=False
    )
    scene = SceneSpec(
        "mp3d",
        str(tmp_path),
        "scene",
        options={
            "mesh": str(tmp_path / "scene.glb"),
            "dataset_config": str(tmp_path / "dataset.json"),
            "resolved_trajectory": [np.eye(4).tolist()],
            "annotation_depth_tolerance_m": 0.05,
        },
    )
    reader = habitat_reader.HabitatReader(scene)
    try:
        frame = next(iter(reader))
        np.testing.assert_array_equal(frame.depth, depth)
        np.testing.assert_array_equal(frame.labels, [[3, 0], [3, 3]])
        np.testing.assert_array_equal(frame.instances, [[3, 0], [3, 3]])
    finally:
        reader.close()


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
