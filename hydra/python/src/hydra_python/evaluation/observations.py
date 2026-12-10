"""Evaluation-only records of annotated surfaces and object visibility."""

from collections import Counter

import numpy as np

from hydra_python.datasets.artifacts import write_json


class Observations:
    def __init__(self, camera, config):
        self.camera = camera
        self.floor_labels = config["floor_labels"]
        self.surface_cells = set()
        self.object_frames = Counter()
        rows, cols = np.indices((camera.height, camera.width))
        ray_x = (cols - camera.cx) / camera.fx
        ray_y = (rows - camera.cy) / camera.fy
        self.ray_norm = np.sqrt(1 + ray_x**2 + ray_y**2)

    def add(self, frame):
        if frame.labels is None or frame.instances is None:
            raise ValueError(
                "Evaluation observations require annotation labels and instances"
            )

        ranges = frame.depth * self.ray_norm
        valid = (
            np.isfinite(ranges)
            & (ranges >= self.camera.min_range)
            & (ranges <= self.camera.max_range)
        )
        ids, counts = np.unique(frame.instances[valid], return_counts=True)
        self.object_frames.update(
            int(i) for i, count in zip(ids, counts) if count >= 100
        )
        rows, cols = np.where(
            valid[::4, ::4] & np.isin(frame.labels[::4, ::4], self.floor_labels)
        )
        rows = rows * 4
        cols = cols * 4
        depth = frame.depth[rows, cols]
        x = (cols - self.camera.cx) * depth / self.camera.fx
        y = (rows - self.camera.cy) * depth / self.camera.fy
        points = np.column_stack((x, y, depth))
        points = points @ frame.world_T_body[:3, :3].T + frame.world_T_body[:3, 3]
        cells = np.floor(points / 0.1).astype(np.int32)
        self.surface_cells.update(map(tuple, cells))

    def save(self, directory):
        cells = np.array(sorted(self.surface_cells), dtype=np.float32).reshape(-1, 3)
        points = (cells + 0.5) * 0.1
        np.save(directory / "observed_surfaces.npy", points)
        write_json(directory / "visible_objects.json", dict(self.object_frames))
