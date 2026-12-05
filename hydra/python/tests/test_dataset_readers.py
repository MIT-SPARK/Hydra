"""Dataset units, pose conventions, and frame association."""

import json
from zipfile import ZipFile

import hydra_python as hydra
import imageio.v3 as iio
import numpy as np
import pytest
from hydra_python.datasets.readers import ARKitReader, ScanNetPPReader, ThreeRScanReader
from hydra_python.datasets.readers.common import rectify
from hydra_python.datasets.types import SceneSpec


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_3rscan_zip_depth_scale_and_frame_id(tmp_path):
    intrinsic = " ".join(str(v) for v in np.eye(4).reshape(-1))
    lines = [
        "m_colorWidth = 2",
        "m_colorHeight = 2",
        "m_depthWidth = 2",
        "m_depthHeight = 2",
        "m_depthShift = 500",
    ]
    for camera in ("Color", "Depth"):
        for field in ("Intrinsic", "Extrinsic"):
            lines.append(f"m_calibration{camera}{field} = {intrinsic}")

    with ZipFile(tmp_path / "sequence.zip", "w") as archive:
        archive.writestr("_info.txt", "\n".join(lines))
        archive.writestr(
            "frame-000030.pose.txt",
            "\n".join(" ".join(str(v) for v in row) for row in np.eye(4)),
        )
        archive.writestr(
            "frame-000030.color.jpg",
            iio.imwrite("<bytes>", np.full((2, 2, 3), 100, np.uint8), extension=".jpg"),
        )
        archive.writestr(
            "frame-000030.depth.pgm",
            b"P5\n2 2\n65535\n" + np.full((2, 2), 1000, ">u2").tobytes(),
        )

    reader = ThreeRScanReader(SceneSpec("3rscan", str(tmp_path), "scene"))
    try:
        frame = next(iter(reader))
        assert frame.timestamp_ns == 1_000_000_000
        assert np.all(frame.depth == 2.0)
    finally:
        reader.close()

    assert not (tmp_path / "sequence").exists()


def test_arkit_inverse_pose_and_confidence(tmp_path):
    name = "scene_1.000"
    for folder in (
        "lowres_depth",
        "lowres_wide",
        "lowres_wide_intrinsics",
        "confidence",
    ):
        (tmp_path / folder).mkdir()

    (tmp_path / "lowres_wide_intrinsics" / (name + ".pincam")).write_text(
        "2 2 1 1 0.5 0.5"
    )
    (tmp_path / "lowres_wide.traj").write_text("1.0 0 0 0 1 0 0\n")
    iio.imwrite(
        tmp_path / "lowres_depth" / (name + ".png"), np.full((2, 2), 2000, np.uint16)
    )
    iio.imwrite(
        tmp_path / "lowres_wide" / (name + ".png"), np.full((2, 2, 3), 100, np.uint8)
    )
    iio.imwrite(
        tmp_path / "confidence" / (name + ".png"), np.array([[0, 2], [2, 2]], np.uint8)
    )
    frame = next(iter(ARKitReader(SceneSpec("arkitscenes", str(tmp_path), "scene"))))
    assert frame.timestamp_ns == 1_000_000_000
    assert frame.world_T_body[0, 3] == -1
    assert frame.depth.tolist() == [[0.0, 2.0], [2.0, 2.0]]


def test_arkit_interpolation_preserves_rotation_and_tracking_gaps(tmp_path):
    intrinsics = tmp_path / "lowres_wide_intrinsics"
    intrinsics.mkdir()
    (intrinsics / "scene_1.000.pincam").write_text("2 2 1 1 0.5 0.5")
    (tmp_path / "lowres_wide.traj").write_text(
        f"0.9 0 0 0 0 0 0\n1.1 0 0 {-np.pi / 2} 0 2 0\n1.5 0 0 0 3 0 0\n"
    )
    reader = ARKitReader(SceneSpec("arkitscenes", str(tmp_path), "scene"))
    pose = reader.pose_at(1.0)
    assert np.allclose(pose[:3, 3], [1, 0, 0])
    diagonal = np.sqrt(0.5)
    assert np.allclose(
        pose[:3, :3], [[diagonal, -diagonal, 0], [diagonal, diagonal, 0], [0, 0, 1]]
    )
    assert np.allclose(reader.pose_at(0.9000005), np.eye(4))
    assert reader.pose_at(0.8) is None
    assert reader.pose_at(1.6) is None
    assert reader.pose_at(1.3) is None


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_scannetpp_preserves_frame_index_and_optical_axes(tmp_path):
    root = tmp_path / "iphone"
    for directory in ("nerfstudio", "rgb", "depth"):
        (root / directory).mkdir(parents=True)

    camera = {"w": 4, "h": 4, "fl_x": 2.0, "fl_y": 2.0, "cx": 1.5, "cy": 1.5}
    metadata = {
        **camera,
        "frames": [
            {
                "file_path": "../rgb/frame_000060.jpg",
                "transform_matrix": np.eye(4).tolist(),
            }
        ],
    }
    (root / "nerfstudio/transforms.json").write_text(json.dumps(metadata))
    iio.imwrite(root / "rgb/frame_000060.jpg", np.full((4, 4, 3), 100, np.uint8))
    iio.imwrite(root / "depth/frame_000060.png", np.full((2, 2), 2000, np.uint16))
    frame = next(iter(ScanNetPPReader(SceneSpec("scannetpp", str(tmp_path), "scene"))))
    assert frame.timestamp_ns == 1_000_000_000
    assert np.allclose(frame.world_T_body, np.diag([1.0, -1.0, -1.0, 1.0]))
    assert np.array_equal(frame.depth, np.full((4, 4), 2))


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_registered_depth_and_labels_share_the_color_remap():
    source = hydra.make_camera(2, 2, 2.5, 1.5, 4, 4)
    camera = hydra.make_camera(2, 2, 1.5, 1.5, 4, 4)
    rgb = np.full((4, 4, 3), 100, np.uint8)
    depth = np.array([[1, 2], [3, 4]], np.float32)
    labels = np.tile(np.arange(1, 5, dtype=np.int32), (4, 1))
    _, depth, labels = rectify(rgb, depth, source, camera, labels=labels)
    expected = [[1, 2, 2, 0], [1, 2, 2, 0], [3, 4, 4, 0], [3, 4, 4, 0]]
    assert np.array_equal(depth, expected)
    assert np.array_equal(labels, np.tile([2, 3, 4, 0], (4, 1)))
