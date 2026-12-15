"""Dataset calibration and native input adapters."""

from pathlib import Path

import imageio.v3 as iio
import numpy as np

import hydra_python as hydra


def camera_from_matrix(K, width, height):
    width = int(width)
    height = int(height)
    return hydra.make_camera(K[0, 0], K[1, 1], K[0, 2], K[1, 2], width, height)


def labels_for(scene, frame_id, *, key="labels"):
    """Read an optional color-aligned label or instance image."""
    directory = scene.options.get(key)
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


def rectify(rgb, depth, source, color_camera, distortion=(), labels=None):
    if depth.shape != rgb.shape[:2]:
        from PIL import Image

        size = (rgb.shape[1], rgb.shape[0])
        depth = np.asarray(
            Image.fromarray(depth).resize(size, Image.Resampling.NEAREST)
        )

    config = hydra.ImageUndistorterConfig()
    config.intrinsics = source.config.intrinsics
    config.distortion = list(distortion)
    config.remap_depth = True
    images = hydra.ImageUndistorter(config).apply(
        color_camera, color=rgb, depth=depth, labels=labels
    )
    return (
        np.asarray(images["color"]),
        np.asarray(images["depth"]),
        None if labels is None else np.asarray(images["labels"]),
    )
