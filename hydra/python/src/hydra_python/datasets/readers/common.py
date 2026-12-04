"""Dataset calibration and native input adapters."""

from pathlib import Path

import imageio.v3 as iio
import numpy as np

import hydra_python as hydra


def camera_from_matrix(matrix, width, height):
    return hydra.make_camera(
        matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2], int(width), int(height)
    )


def labels_for(scene, frame_id):
    directory = scene.options.get("labels")
    if directory is None:
        return None

    return iio.imread(Path(directory) / f"{frame_id}.png").astype(np.int32)


def align_depth(depth, depth_camera, color_camera, color_T_depth):
    registered = np.array_equal(color_T_depth, np.eye(4))
    if registered:
        config = hydra.ImageUndistorterConfig()
        config.remap_depth = True
    else:
        config = hydra.DepthImageRectifierConfig()
        config.color_T_depth = color_T_depth

    config.intrinsics = depth_camera.config.intrinsics
    adapter = (
        hydra.ImageUndistorter(config)
        if registered
        else hydra.DepthImageRectifier(config)
    )
    return np.asarray(adapter.apply(color_camera, depth=depth)["depth"])


def remap_labels(labels, mapping):
    if not mapping:
        return np.zeros_like(labels, dtype=np.int32)

    config = hydra.LabelRemapperConfig()
    config.mapping = {int(key): int(value) for key, value in mapping.items()}
    config.default_label = 0
    return np.asarray(hydra.LabelRemapper(config).apply(None, labels=labels)["labels"])
