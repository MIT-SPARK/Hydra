"""ScanNet stream units and timestamps."""

import struct
import zlib
from zipfile import ZipFile

import hydra_python as hydra
import imageio.v3 as iio
import numpy as np
import pytest
from hydra_python.datasets.readers.scannet import ScanNetReader
from hydra_python.datasets.types import SceneSpec


def write_scannet_stream(root, stamps):
    intrinsic = np.eye(4, dtype="<f4")
    pose = intrinsic.copy()
    pose[0, 3] = 3
    color = iio.imwrite("<bytes>", np.full((2, 2, 3), 100, np.uint8), extension=".png")
    depth = zlib.compress(np.full((2, 2), 2500, "<u2").tobytes())
    with (root / "scene.sens").open("wb") as stream:
        stream.write(struct.pack("<IQ", 4, 4) + b"test")
        for _ in range(4):
            stream.write(intrinsic.tobytes())

        stream.write(struct.pack("<iiIIIIfQ", 1, 1, 2, 2, 2, 2, 1000.0, len(stamps)))
        for stamp in stamps:
            stream.write(
                pose.tobytes()
                + struct.pack("<QQQQ", stamp, stamp, len(color), len(depth))
            )
            stream.write(color + depth)


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_native_scannet_stream_units(tmp_path):
    write_scannet_stream(tmp_path, [1_000_000])
    frame = next(iter(ScanNetReader(SceneSpec("scannet", str(tmp_path), "scene"))))
    assert frame.timestamp_ns == 1_000_000_000
    assert frame.world_T_body[0, 3] == 3
    assert np.all(frame.depth == 2.5)
    assert frame.rgb.shape == (2, 2, 3)


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_scannet_missing_timestamps_require_explicit_frame_rate(tmp_path):
    write_scannet_stream(tmp_path, [0, 0, 0])
    scene = SceneSpec("scannet", str(tmp_path), "scene")
    with pytest.raises(ValueError, match="options.fps"):
        list(ScanNetReader(scene))

    scene.options["fps"] = 20
    frames = list(ScanNetReader(scene))
    assert [frame.timestamp_ns for frame in frames] == [0, 50_000_000, 100_000_000]


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_scannet_zipped_instances_follow_color_sampling_and_intrinsics(tmp_path):
    write_scannet_stream(tmp_path, [1_000_000])
    labels = np.array([[3, 5], [5, 3]], dtype=np.uint16)
    instances = np.array([[7, 0], [0, 7]], dtype=np.uint16)
    for kind, image in (("labels", labels), ("instances", instances)):
        with ZipFile(tmp_path / f"{kind}.zip", "w") as archive:
            archive.writestr(
                f"{kind}-filt/0.png",
                iio.imwrite("<bytes>", image, extension=".png"),
            )

    scene = SceneSpec(
        "scannet",
        str(tmp_path),
        "scene",
        {
            "labels": str(tmp_path / "labels.zip"),
            "instances": str(tmp_path / "instances.zip"),
            "image_stride": 2,
        },
    )
    reader = ScanNetReader(scene)
    try:
        frame = next(iter(reader))
        assert frame.rgb.shape == (1, 1, 3)
        assert frame.depth.tolist() == [[2.5]]
        assert frame.labels.tolist() == [[3]]
        assert frame.instances.tolist() == [[7]]
        assert reader.camera.config.fx == 0.5
    finally:
        reader.close()
