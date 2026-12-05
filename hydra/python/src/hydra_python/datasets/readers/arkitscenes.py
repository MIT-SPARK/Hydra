import imageio.v3 as iio
import numpy as np
from scipy.spatial.transform import Rotation

import hydra_python as hydra
from hydra_python.datasets.readers.common import labels_for, rectify
from hydra_python.datasets.types import Frame
from hydra_python.trajectory import Pose, Trajectory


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
        poses = np.loadtxt(self.root / "lowres_wide.traj", ndmin=2)
        self.tolerance = scene.options.get("sync_tolerance_s", 0.005)
        rotations = Rotation.from_rotvec(poses[:, 1:4]).inv()
        positions = -rotations.apply(poses[:, 4:7])
        self.trajectory = Trajectory(
            np.rint(poses[:, 0] * 1e9).astype(np.int64),
            [Pose(r, p) for r, p in zip(rotations, positions)],
        )

    def pose_at(self, stamp):
        times = self.trajectory.times
        timestamp = round(stamp * 1e9)
        nearest = int(np.argmin(abs(times - timestamp)))
        if abs(times[nearest] - timestamp) <= 1000:
            return self.trajectory[nearest][1].matrix()

        upper = int(np.searchsorted(times, timestamp))
        if upper == 0 or upper == len(times):
            return None

        max_gap = self.scene.options.get("max_pose_gap_s", 0.2)
        if times[upper] - times[upper - 1] > round(max_gap * 1e9) + 1:
            return None

        return self.trajectory.pose(timestamp).matrix()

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
