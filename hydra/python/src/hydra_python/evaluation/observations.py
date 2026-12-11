"""Evaluation-only records of annotated surfaces and object visibility."""

from collections import Counter

import numpy as np

from hydra_python.datasets.artifacts import write_json
from hydra_python.evaluation.config import EvaluationConfig


def _cell_centers(cells, resolution):
    indices = np.asarray(sorted(cells), dtype=np.float32).reshape(-1, 3)
    return (indices + 0.5) * resolution


class Observations:
    def __init__(self, camera, config: EvaluationConfig):
        self.camera = camera
        self.config = config
        self.object_surfaces = {}
        self.object_bounds = {}
        self.surface_cells = set()
        self.object_frames = Counter()
        rows, cols = np.indices((camera.height, camera.width))
        ray_x = (cols - camera.cx) / camera.fx
        ray_y = (rows - camera.cy) / camera.fy
        self.ray_norm = np.sqrt(1 + ray_x**2 + ray_y**2)

    def add(self, frame):
        """Record annotated object visibility and configured geometry from a frame."""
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
        if self.config.object_bounds or self.config.object_surface_resolution:
            self._add_object_geometry(frame, valid)

        rows, cols = np.where(
            valid[::4, ::4] & np.isin(frame.labels[::4, ::4], self.config.floor_labels)
        )
        rows = rows * 4
        cols = cols * 4
        points = self._points(frame, rows, cols)
        cells = np.floor(points / 0.1).astype(np.int32)
        self.surface_cells.update(map(tuple, cells))

    def _points(self, frame, rows, cols):
        depth = frame.depth[rows, cols]
        x = (cols - self.camera.cx) * depth / self.camera.fx
        y = (rows - self.camera.cy) * depth / self.camera.fy
        points = np.column_stack((x, y, depth))
        return points @ frame.world_T_body[:3, :3].T + frame.world_T_body[:3, 3]

    def _add_object_geometry(self, frame, valid):
        stride = self.config.object_stride
        rows, cols = np.where(
            valid[::stride, ::stride] & (frame.instances[::stride, ::stride] != 0)
        )
        rows = rows * stride
        cols = cols * stride
        points = self._points(frame, rows, cols)
        ids = frame.instances[rows, cols]
        for instance in np.unique(ids):
            observed = points[ids == instance]
            if self.config.object_bounds:
                bounds = np.array([observed.min(axis=0), observed.max(axis=0)])
                previous = self.object_bounds.get(int(instance), bounds)
                self.object_bounds[int(instance)] = np.array(
                    [
                        np.minimum(bounds[0], previous[0]),
                        np.maximum(bounds[1], previous[1]),
                    ]
                )

            if self.config.object_surface_resolution:
                cells = np.floor(
                    observed / self.config.object_surface_resolution
                ).astype(np.int32)
                self.object_surfaces.setdefault(int(instance), set()).update(
                    map(tuple, cells)
                )

    def save(self, directory):
        """Write visibility and geometry records into an existing directory."""
        points = _cell_centers(self.surface_cells, 0.1)
        np.save(directory / "observed_surfaces.npy", points)
        write_json(directory / "visible_objects.json", dict(self.object_frames))
        if self.config.object_surface_resolution:
            np.savez_compressed(
                directory / "object_surfaces.npz",
                **{
                    str(instance): _cell_centers(
                        cells, self.config.object_surface_resolution
                    )
                    for instance, cells in self.object_surfaces.items()
                },
            )

        if self.config.object_bounds:
            write_json(
                directory / "observed_objects.json",
                {str(key): box.tolist() for key, box in self.object_bounds.items()},
            )
