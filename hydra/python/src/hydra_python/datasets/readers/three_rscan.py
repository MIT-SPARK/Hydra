import io
from zipfile import ZipFile

import imageio.v3 as iio
import numpy as np

from hydra_python.datasets.readers.common import (
    align_depth,
    camera_from_matrix,
    labels_for,
)
from hydra_python.datasets.types import Frame


class ThreeRScanReader:
    def __init__(self, scene):
        self.scene = scene
        self.root = scene.root / "sequence"
        self.archive = (
            ZipFile(scene.root / "sequence.zip") if not self.root.is_dir() else None
        )
        self.info = {}
        for line in self.read("_info.txt").decode().splitlines():
            if "=" in line:
                key, value = line.split("=", 1)
                self.info[key.strip()] = value.strip()

        def camera(prefix):
            k = np.fromstring(
                self.info[f"m_calibration{prefix}Intrinsic"], sep=" "
            ).reshape(4, 4)
            return camera_from_matrix(
                k,
                self.info[f"m_{prefix.lower()}Width"],
                self.info[f"m_{prefix.lower()}Height"],
            )

        self.camera = camera("Color")
        self.depth_camera = camera("Depth")
        color_ext = np.fromstring(
            self.info["m_calibrationColorExtrinsic"], sep=" "
        ).reshape(4, 4)
        depth_ext = np.fromstring(
            self.info["m_calibrationDepthExtrinsic"], sep=" "
        ).reshape(4, 4)
        self.color_T_depth = np.linalg.inv(color_ext) @ depth_ext
        self.annotations = None
        source = scene.options.get("annotation_source", "images")
        if source not in ("images", "mesh"):
            raise ValueError("3RScan annotation_source must be images or mesh")

        if source == "mesh":
            from hydra_python.datasets.readers.mesh_annotations import MeshAnnotations

            if scene.options.get("labels") or scene.options.get("instances"):
                raise ValueError(
                    "Mesh annotations cannot be combined with annotation images"
                )

            self.annotations = MeshAnnotations(
                scene.root,
                self.camera.config,
                scene.options.get("category_mapping"),
                scene.options.get("annotation_tolerance_m", 0.075),
            )

    def read(self, name):
        return (
            self.archive.read(name) if self.archive else (self.root / name).read_bytes()
        )

    def close(self):
        if self.archive:
            self.archive.close()

    def __iter__(self):
        names = (
            self.archive.namelist()
            if self.archive
            else [p.name for p in self.root.iterdir()]
        )
        for name in sorted(n for n in names if n.endswith(".color.jpg")):
            stem = name.removesuffix(".color.jpg")
            index = int(stem.split("-")[-1])
            depth = iio.imread(io.BytesIO(self.read(f"{stem}.depth.pgm"))).astype(
                np.float32
            )
            depth /= float(self.info["m_depthShift"])
            frame = Frame(
                stem,
                round(index * 1e9 / self.scene.options.get("fps", 30)),
                np.loadtxt(io.BytesIO(self.read(f"{stem}.pose.txt"))),
                iio.imread(io.BytesIO(self.read(name))),
                align_depth(depth, self.depth_camera, self.camera, self.color_T_depth),
                labels_for(self.scene, stem),
                labels_for(self.scene, stem, key="instances"),
            )
            if self.annotations is not None:
                frame.labels, frame.instances = self.annotations.project(frame)

            yield frame
