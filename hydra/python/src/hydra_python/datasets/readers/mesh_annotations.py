"""Project 3RScan mesh categories and instance identities onto observed depth."""

import json

import numpy as np


class MeshAnnotations:
    """Associate depth points with annotated mesh vertices within a tolerance."""

    def __init__(self, root, camera, mapping, tolerance_m=0.075):
        try:
            import trimesh
            from scipy.spatial import cKDTree
        except ImportError as error:
            raise ImportError("Mesh annotations require trimesh and scipy") from error

        if not mapping or not np.isfinite(tolerance_m) or tolerance_m <= 0:
            raise ValueError(
                "Provide category_mapping and positive annotation tolerance"
            )

        mesh = trimesh.load(root / "labels.instances.annotated.v2.ply", process=False)
        segments = np.asarray(
            json.loads((root / "mesh.refined.0.010000.segs.v2.json").read_text())[
                "segIndices"
            ]
        )
        if not len(mesh.vertices) or len(mesh.vertices) != len(segments):
            raise ValueError("Mesh vertices and annotation segments differ in size")

        self.labels = np.zeros(len(segments), dtype=np.int32)
        self.instances = np.zeros(len(segments), dtype=np.int32)
        groups = json.loads((root / "semseg.v2.json").read_text())["segGroups"]
        for group in groups:
            selected = np.isin(segments, group["segments"])
            self.labels[selected] = mapping.get(group["label"].split(" /")[0], 0)
            self.instances[selected] = int(group["id"])

        self.tree = cKDTree(mesh.vertices)
        self.tolerance_m = tolerance_m
        rows, cols = np.indices((camera.height, camera.width))
        self.rays = np.stack(
            (
                (cols - camera.cx) / camera.fx,
                (rows - camera.cy) / camera.fy,
                np.ones_like(rows),
            ),
            axis=-1,
        )

    def project(self, frame):
        """Return semantic and instance images on the frame's depth pixel grid."""
        if frame.depth.shape != self.rays.shape[:2]:
            raise ValueError("Annotation depth shape does not match the color camera")

        points = (self.rays * frame.depth[..., None]).reshape(-1, 3)
        points = points @ frame.world_T_body[:3, :3].T + frame.world_T_body[:3, 3]
        valid = np.isfinite(points).all(axis=1) & (frame.depth.ravel() > 0)
        labels = np.zeros(len(points), dtype=np.int32)
        instances = np.zeros(len(points), dtype=np.int32)
        distances, indices = self.tree.query(points[valid])
        matched = distances <= self.tolerance_m
        pixels = np.flatnonzero(valid)[matched]
        labels[pixels] = self.labels[indices[matched]]
        instances[pixels] = self.instances[indices[matched]]
        return labels.reshape(frame.depth.shape), instances.reshape(frame.depth.shape)
