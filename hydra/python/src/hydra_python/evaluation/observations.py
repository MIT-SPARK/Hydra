"""Evaluation-only records of annotated surfaces and object visibility."""

from collections import Counter

import numpy as np

from hydra_python.datasets.artifacts import write_json


class Observations:
    def __init__(self, camera, config):
        self.camera = camera
        self.floor_labels = config.get("floor_labels", [])
        self.record_object_bounds = config.get("object_bounds", False)
        self.object_stride = int(config.get("object_stride", 4))
        if self.object_stride < 1:
            raise ValueError("Object observation stride must be positive")

        self.object_surface_resolution = float(
            config.get("object_surface_resolution", 0)
        )
        if (
            not np.isfinite(self.object_surface_resolution)
            or self.object_surface_resolution < 0
        ):
            raise ValueError("Object surface resolution must be finite and nonnegative")

        self.object_surfaces = {}
        self.object_bounds = {}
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
        if self.record_object_bounds:
            self.add_object_bounds(frame, valid)

        if self.object_surface_resolution:
            self.add_object_surfaces(frame, valid)

        rows, cols = np.where(
            valid[::4, ::4] & np.isin(frame.labels[::4, ::4], self.floor_labels)
        )
        rows = rows * 4
        cols = cols * 4
        points = self.points(frame, rows, cols)
        cells = np.floor(points / 0.1).astype(np.int32)
        self.surface_cells.update(map(tuple, cells))

    def points(self, frame, rows, cols):
        depth = frame.depth[rows, cols]
        x = (cols - self.camera.cx) * depth / self.camera.fx
        y = (rows - self.camera.cy) * depth / self.camera.fy
        points = np.column_stack((x, y, depth))
        return points @ frame.world_T_body[:3, :3].T + frame.world_T_body[:3, 3]

    def add_object_bounds(self, frame, valid):
        stride = self.object_stride
        rows, cols = np.where(
            valid[::stride, ::stride] & (frame.instances[::stride, ::stride] != 0)
        )
        rows = rows * stride
        cols = cols * stride
        points = self.points(frame, rows, cols)
        ids, inverse = np.unique(frame.instances[rows, cols], return_inverse=True)
        lower = np.full((len(ids), 3), np.inf)
        upper = np.full((len(ids), 3), -np.inf)
        np.minimum.at(lower, inverse, points)
        np.maximum.at(upper, inverse, points)
        for instance, low, high in zip(ids, lower, upper):
            previous = self.object_bounds.get(int(instance))
            if previous is not None:
                low = np.minimum(low, previous[0])
                high = np.maximum(high, previous[1])

            self.object_bounds[int(instance)] = np.array([low, high])

    def add_object_surfaces(self, frame, valid):
        stride = self.object_stride
        selected = valid[::stride, ::stride] & (
            frame.instances[::stride, ::stride] != 0
        )
        rows, cols = np.where(selected)
        rows *= stride
        cols *= stride
        points = self.points(frame, rows, cols)
        cells = np.floor(points / self.object_surface_resolution).astype(np.int32)
        ids = frame.instances[rows, cols]
        for instance in np.unique(ids):
            unique = np.unique(cells[ids == instance], axis=0)
            self.object_surfaces.setdefault(int(instance), set()).update(
                map(tuple, unique)
            )

    def save(self, directory):
        cells = np.array(sorted(self.surface_cells), dtype=np.float32).reshape(-1, 3)
        points = (cells + 0.5) * 0.1
        np.save(directory / "observed_surfaces.npy", points)
        write_json(directory / "visible_objects.json", dict(self.object_frames))
        if self.object_surface_resolution:
            np.savez_compressed(
                directory / "object_surfaces.npz",
                **{
                    str(instance): (
                        np.asarray(sorted(cells), dtype=np.float32).reshape(-1, 3) + 0.5
                    )
                    * self.object_surface_resolution
                    for instance, cells in self.object_surfaces.items()
                },
            )

        if self.record_object_bounds:
            write_json(
                directory / "observed_objects.json",
                {str(key): box.tolist() for key, box in self.object_bounds.items()},
            )
