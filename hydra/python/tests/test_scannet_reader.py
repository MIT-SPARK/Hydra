"""ScanNet stream units and timestamps."""

import struct
import zlib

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
