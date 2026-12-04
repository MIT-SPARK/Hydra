import json
from pathlib import Path

import imageio.v3 as iio
import numpy as np

import hydra_python as hydra
from hydra_python.datasets.readers.common import labels_for, rectify
from hydra_python.datasets.types import Frame


class ScanNetPPReader:
    """Read the official toolkit's undistorted iPhone transforms and extracted frames."""

    def __init__(self, scene):
        self.scene = scene
        self.root = scene.root / "iphone"
        self.metadata = json.loads(
            (self.root / "nerfstudio/transforms.json").read_text()
        )
        node = {**self.metadata, **self.metadata["frames"][0]}
        self.camera = hydra.make_camera(
            node["fl_x"], node["fl_y"], node["cx"], node["cy"], node["w"], node["h"]
        )

    def __iter__(self):
        frames = sorted(self.metadata["frames"], key=lambda row: row["file_path"])
        for row in frames:
            path = Path(row["file_path"])
            index = int(path.stem.rsplit("_", 1)[-1])
            node = {**self.metadata, **row}
            source = hydra.make_camera(
                node["fl_x"], node["fl_y"], node["cx"], node["cy"], node["w"], node["h"]
            )
            pose = np.asarray(row["transform_matrix"], dtype=float) @ np.diag(
                [1, -1, -1, 1]
            )
            depth_path = self.root / "depth" / path.with_suffix(".png").name
            depth = iio.imread(depth_path).astype(np.float32) / 1000
            # Nerfstudio file paths are relative to the transforms file directory.
            rgb = iio.imread(self.root / "nerfstudio" / path)
            distortion = [node.get(k, 0.0) for k in ("k1", "k2", "p1", "p2", "k3")]
            labels = labels_for(self.scene, path.stem)
            rgb, depth, labels = rectify(
                rgb, depth, source, self.camera, distortion, labels
            )
            yield Frame(
                path.stem,
                round(index * 1e9 / self.scene.options.get("fps", 60)),
                pose,
                rgb,
                depth,
                labels,
            )
