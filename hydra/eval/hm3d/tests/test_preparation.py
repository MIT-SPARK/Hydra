"""Checks for observation-based features and benchmark ground-truth preparation."""

import importlib.util
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

_SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_SCRIPTS))
_SPEC = importlib.util.spec_from_file_location("prepare", _SCRIPTS / "prepare.py")
prepare = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(prepare)


def test_ground_truth_uses_observed_regions_and_preserves_floor_projection(tmp_path):
    scene = "00824-Dd4bFSTQ8gi"
    args = SimpleNamespace(
        dataset=tmp_path / "raw", hovsg=tmp_path / "hovsg", output=tmp_path / "scenes"
    )
    folder = prepare.scene_paths(args, scene)
    metadata = args.hovsg / "hovsg/data/hm3dsem/metadata"
    (metadata / "poses").mkdir(parents=True)
    (metadata / "Per_Scene_Region_Labels.csv").write_text(
        f"Scene Name,Region #,Region Category\n{scene},0,office\n{scene},1,bedroom\n"
    )
    (metadata / "Per_Scene_Floor_Sep.csv").write_text(
        f'Scene Name,Separation Heights\n{scene},"[0, 3]"\n'
    )
    pose = np.eye(4)
    pose[1, 3] = 1.5
    np.savetxt(metadata / "poses" / f"{scene}.txt", pose.reshape(1, 16))
    raw = args.dataset / "val" / scene
    raw.mkdir(parents=True)
    (raw / "Dd4bFSTQ8gi.semantic.txt").write_text(
        'HM3D Semantic Annotations\n1,FF0000,"chair",0\n2,00FF00,"bed",1\n'
    )
    (folder / "observations.json").write_text(
        json.dumps(dict(width=20, height=10, frame_count=1, total_trajectory_frames=1))
    )
    paths = prepare.frame_paths(folder, scene, 0)
    for key in ("depth", "semantic"):
        paths[key].parent.mkdir()

    depth = np.zeros((10, 20), dtype=np.uint16)
    semantic = np.zeros((10, 20), dtype=np.uint16)
    depth[5, 10], semantic[5, 10] = 1000, 1
    Image.fromarray(depth).save(paths["depth"])
    np.save(paths["semantic"], semantic)
    prepare.ground_truth(args, scene)
    result = json.loads((folder / "ground_truth.json").read_text())
    assert len(result["rooms"]) == 1
    room = result["rooms"][0]
    assert room["id"] == 0
    assert room["floor"] == 0
    assert room["label"] == 1  # vocabulary is [bedroom, office]
    np.testing.assert_allclose(room["points"], [[0.025, 0, 1.025]])


def test_place_footprints_preserve_directional_traversability_extent():
    attrs = dict(
        type="TravNodeAttributes",
        position=[0, 0, 7],
        radii=[1, 2, 1, 2],
        min_radius=1,
        max_radius=2,
    )
    points = prepare.place_footprint(attrs)
    assert len(points) > 0
    # The +Y extent exceeds +X. A bounding disk would incorrectly include both.
    assert np.any((np.abs(points[:, 0]) < 0.05) & (points[:, 1] > 1.9))
    assert not np.any((points[:, 0] > 1.1) & (np.abs(points[:, 1]) < 0.05))
    # Angular interpolation includes a point outside the straight polygon chord.
    np.testing.assert_allclose(
        points[np.linalg.norm(points - [0.925, 0.925], axis=1).argmin()],
        [0.925, 0.925],
    )
    disk = prepare.place_footprint(
        dict(type="PlaceNodeAttributes", position=[0, 0, 7], distance=1)
    )
    assert len(disk) > 0
    assert np.all(np.linalg.norm(disk, axis=1) <= 1)


@pytest.mark.skipif(
    not os.environ.get("HYDRA_REGION_BENCHMARK"),
    reason="Set HYDRA_REGION_BENCHMARK for native pipeline checks",
)
def test_reruns_use_current_keyframes(tmp_path):
    scene = "00824-Dd4bFSTQ8gi"
    folder = tmp_path / "observations" / scene
    folder.mkdir(parents=True)
    (folder / "observations.json").write_text(
        json.dumps(dict(width=20, height=10, frame_count=3, total_trajectory_frames=3))
    )
    poses = []
    for index in range(3):
        pose = np.eye(4)
        pose[0, 3] = index * 0.6
        poses.append(pose)
        paths = prepare.frame_paths(folder, scene, index)
        for key in ("rgb", "depth"):
            paths[key].parent.mkdir(exist_ok=True)

        Image.fromarray(np.zeros((10, 20, 3), dtype=np.uint8)).save(paths["rgb"])
        Image.fromarray(np.full((10, 20), 1000, dtype=np.uint16)).save(paths["depth"])

    metadata = tmp_path / "hovsg/hovsg/data/hm3dsem/metadata/poses"
    metadata.mkdir(parents=True)
    np.savetxt(metadata / f"{scene}.txt", np.asarray(poses).reshape(3, 16))
    args = SimpleNamespace(
        output=tmp_path / "scenes",
        hovsg=tmp_path / "hovsg",
        place_source="gvd",
        camera_height=0.0,
        stride=1,
        max_frames=None,
    )
    destination = prepare.scene_paths(args, scene)
    for name in ("observations.json", "rgb", "depth"):
        (destination / name).symlink_to(folder / name)

    prepare.reconstruct(args, scene)
    np.testing.assert_array_equal(prepare.keyframe_indices(destination), [0, 2])
    first = json.loads((destination / "reconstruction.json").read_text())
    args.max_frames = 1
    prepare.reconstruct(args, scene)
    np.testing.assert_array_equal(prepare.keyframe_indices(destination), [0])
    second = json.loads((destination / "reconstruction.json").read_text())
    assert first["keyframe_directory"] != second["keyframe_directory"]


@pytest.mark.parametrize("rendered", [1, 3])
def test_export_rejects_partial_runs(tmp_path, rendered):
    scene = "00824-Dd4bFSTQ8gi"
    args = SimpleNamespace(output=tmp_path)
    folder = prepare.scene_paths(args, scene)
    (folder / "observations.json").write_text(
        json.dumps(dict(frame_count=rendered, total_trajectory_frames=3))
    )
    (folder / "reconstruction.json").write_text(
        json.dumps(dict(input_frames=1, stride=1))
    )
    with pytest.raises(ValueError, match="Partial"):
        prepare.export(args, scene)


@pytest.mark.skipif(
    not os.environ.get("HYDRA_REGION_BENCHMARK"),
    reason="Set HYDRA_REGION_BENCHMARK for native pipeline checks",
)
def test_features_use_visible_surfaces(tmp_path):
    scene = "00824-Dd4bFSTQ8gi"
    (tmp_path / "observations.json").write_text(json.dumps(dict(width=20, height=10)))
    paths = prepare.frame_paths(tmp_path, scene, 0)
    for key in ("depth", "pose"):
        paths[key].parent.mkdir()

    Image.fromarray(np.full((10, 20), 1000, dtype=np.uint16)).save(paths["depth"])
    np.savetxt(paths["pose"], np.eye(4))
    args = SimpleNamespace(executable=os.environ["HYDRA_REGION_BENCHMARK"])
    result = prepare.assign_features_native(
        tmp_path,
        scene,
        [10, 20],
        np.array([[0, 1, 0], [0, 2, 0]]),
        dict(indices=[0], features=np.array([[1.0, 0.0]])),
        args,
    )
    assert result["ids"] == [10, 20]
    assert result["embeddings"] == [[1.0, 0.0], []]
    assert [entry["count"] for entry in result["statistics"]] == [1, 0]
