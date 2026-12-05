import json

import imageio.v3 as iio
import numpy as np

import hydra_python as hydra
from hydra_python.datasets.types import Frame


class PreparedReader:
    """Portable manifest reader for additional datasets and prepared projections."""

    def __init__(self, scene):
        self.scene = scene
        self.metadata = json.loads((scene.root / "scene.json").read_text())
        self.camera = hydra.make_camera(**self.metadata["camera"])

    def __iter__(self):
        for row in self.metadata["frames"]:
            root = self.scene.root
            yield Frame(
                str(row["id"]),
                int(row["timestamp_ns"]),
                np.array(row["world_T_camera"]),
                iio.imread(root / row["rgb"]),
                iio.imread(root / row["depth"]).astype(np.float32)
                * self.metadata["depth_scale"],
                None
                if not row.get("labels")
                else iio.imread(root / row["labels"]).astype(np.int32),
            )
