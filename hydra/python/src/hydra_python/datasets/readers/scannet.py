import io
import struct
import zlib
from pathlib import Path
from zipfile import ZipFile

import imageio.v3 as iio
import numpy as np

from hydra_python.datasets.readers.common import (
    align_depth,
    camera_from_matrix,
)
from hydra_python.datasets.types import Frame


class AnnotationImages:
    """Read frame-indexed annotations from a directory or a native ScanNet ZIP."""

    def __init__(self, path):
        self.path = Path(path) if path else None
        self.archive = (
            ZipFile(self.path) if self.path and self.path.suffix == ".zip" else None
        )
        self.members = {}
        if self.archive:
            self.members = {
                Path(name).stem: name
                for name in self.archive.namelist()
                if name.endswith(".png")
            }

    def read(self, frame_id):
        if self.path is None:
            return None

        if self.archive is None:
            source = self.path / f"{frame_id}.png"
        else:
            source = io.BytesIO(self.archive.read(self.members[str(frame_id)]))

        return iio.imread(source).astype(np.int32)

    def close(self):
        if self.archive:
            self.archive.close()


class ScanNetReader:
    """Read native .sens streams without expanding the complete sequence."""

    def __init__(self, scene):
        self.scene = scene
        self.fps = scene.options.get("fps")
        if self.fps is not None and (not np.isfinite(self.fps) or self.fps <= 0):
            raise ValueError("ScanNet frame rate must be finite and positive")

        self.path = next(scene.root.glob("*.sens"))
        with self.path.open("rb") as stream:
            if self.read(stream, "I") != 4:
                raise ValueError("Only ScanNet sensor version 4 is supported")

            stream.read(self.read(stream, "Q"))
            color_k = self.matrix(stream)
            color_ext = self.matrix(stream)
            depth_k = self.matrix(stream)
            depth_ext = self.matrix(stream)
            self.compression = (self.read(stream, "i"), self.read(stream, "i"))
            cw, ch, dw, dh = (self.read(stream, "I") for _ in range(4))
            self.depth_scale = 1 / self.read(stream, "f")
            self.count = self.read(stream, "Q")
            self.offset = stream.tell()
        if self.compression[0] not in (1, 2) or self.compression[1] != 1:
            raise ValueError("Expected PNG/JPEG color and zlib uint16 depth")

        self.depth_camera = camera_from_matrix(depth_k, dw, dh)
        self.color_T_depth = np.linalg.inv(color_ext) @ depth_ext
        self.image_stride = int(scene.options.get("image_stride", 1))
        if self.image_stride < 1:
            raise ValueError("ScanNet image_stride must be positive")

        color_k[:2] /= self.image_stride
        self.camera = camera_from_matrix(
            color_k,
            (cw + self.image_stride - 1) // self.image_stride,
            (ch + self.image_stride - 1) // self.image_stride,
        )
        self.labels = AnnotationImages(scene.options.get("labels"))
        try:
            self.instances = AnnotationImages(scene.options.get("instances"))
        except Exception:
            self.labels.close()
            raise

    def close(self):
        self.labels.close()
        self.instances.close()

    def annotation(self, source, index):
        image = source.read(index)
        if image is None:
            return None

        return image[:: self.image_stride, :: self.image_stride]

    @staticmethod
    def read(stream, fmt):
        return struct.unpack("<" + fmt, stream.read(struct.calcsize("<" + fmt)))[0]

    @staticmethod
    def matrix(stream):
        return np.frombuffer(stream.read(64), "<f4").reshape(4, 4).astype(float)

    def __iter__(self):
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            for index in range(self.count):
                pose = self.matrix(stream)
                stamp = (
                    self.read(stream, "Q") * 1000
                )  # SensorData timestamps are microseconds
                self.read(stream, "Q")
                color_size = self.read(stream, "Q")
                depth_size = self.read(stream, "Q")
                rgb = iio.imread(io.BytesIO(stream.read(color_size)))
                decoded = zlib.decompress(stream.read(depth_size))
                depth = np.frombuffer(decoded, "<u2").astype(np.float32)
                depth = depth.reshape(
                    self.depth_camera.config.height, self.depth_camera.config.width
                )
                if not np.isfinite(pose).all():
                    continue

                if self.fps is not None:
                    stamp = round(index * 1e9 / self.fps)
                elif stamp == 0 and index > 0:
                    raise ValueError(
                        "ScanNet recording has no timestamp; set options.fps "
                        "to use frame-index timing"
                    )

                yield Frame(
                    source_id=str(index),
                    timestamp_ns=stamp,
                    world_T_body=pose,
                    rgb=rgb[:: self.image_stride, :: self.image_stride].copy(),
                    depth=align_depth(
                        depth * self.depth_scale,
                        self.depth_camera,
                        self.camera,
                        self.color_T_depth,
                    ),
                    labels=self.annotation(self.labels, index),
                    instances=self.annotation(self.instances, index),
                )
