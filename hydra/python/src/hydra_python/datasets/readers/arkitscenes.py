import imageio.v3 as iio
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import hydra_python as hydra
from hydra_python.datasets.readers.common import labels_for, rectify
from hydra_python.datasets.types import Frame


class ARKitReader:
    def __init__(self, scene):
        self.scene = scene
        self.root = scene.root
        self.files = sorted((self.root / "lowres_depth").glob("*.png"))
        self.intrinsics = sorted(
            (self.root / "lowres_wide_intrinsics").glob("*.pincam")
        )
        self.camera = self.read_camera(self.intrinsics[0])
        self.times = np.array([self.stamp(p) for p in self.intrinsics])
        self.poses = np.loadtxt(self.root / "lowres_wide.traj", ndmin=2)
        self.tolerance = scene.options.get("sync_tolerance_s", 0.005)
        rotations = Rotation.from_rotvec(self.poses[:, 1:4]).inv()
        self.positions = -rotations.apply(self.poses[:, 4:7])
        self.rotations = rotations
        self.interpolation = (
            Slerp(self.poses[:, 0], rotations) if len(self.poses) > 1 else None
        )

    def pose_at(self, stamp):
        """Interpolate camera poses without extrapolating beyond the trajectory."""
        times = self.poses[:, 0]
        nearest = int(np.argmin(abs(times - stamp)))
        pose = np.eye(4)
        if abs(times[nearest] - stamp) <= 1e-6:
            pose[:3, :3] = self.rotations[nearest].as_matrix()
            pose[:3, 3] = self.positions[nearest]
            return pose

        upper = int(np.searchsorted(times, stamp))
        if upper == 0 or upper == len(times):
            return None

        lower = upper - 1
        gap = times[upper] - times[lower]
        if gap > self.scene.options.get("max_pose_gap_s", 0.2) + 1e-9:
            return None

        fraction = (stamp - times[lower]) / gap
        pose[:3, :3] = self.interpolation(stamp).as_matrix()
        pose[:3, 3] = (1 - fraction) * self.positions[
            lower
        ] + fraction * self.positions[upper]
        return pose

    @staticmethod
    def stamp(path):
        return float(path.stem.rsplit("_", 1)[1])

    @staticmethod
    def read_camera(path):
        w, h, fx, fy, cx, cy = np.loadtxt(path)
        return hydra.make_camera(fx, fy, cx, cy, int(w), int(h))

    def __iter__(self):
        # .traj stores world-to-camera in ARKitScenes' supplied conversion utility.
        for path in self.files:
            stamp = self.stamp(path)
            pose = self.pose_at(stamp)
            if pose is None:
                continue

            camera_idx = int(np.argmin(abs(self.times - stamp)))
            if abs(self.times[camera_idx] - stamp) > self.tolerance:
                raise ValueError(f"No synchronized calibration for {path.name}")

            source = self.read_camera(self.intrinsics[camera_idx])
            rgb = iio.imread(self.root / "lowres_wide" / path.name)
            depth = iio.imread(path).astype(np.float32) / 1000
            confidence = self.root / "confidence" / path.name
            if confidence.exists():
                depth[
                    iio.imread(confidence) < self.scene.options.get("min_confidence", 1)
                ] = 0

            labels = labels_for(self.scene, path.stem)
            rgb, depth, labels = rectify(rgb, depth, source, self.camera, labels=labels)

            yield Frame(path.stem, round(stamp * 1e9), pose, rgb, depth, labels)
