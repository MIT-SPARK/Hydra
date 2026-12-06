"""Habitat frames and reproducible camera trajectories."""

from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from hydra_python.datasets.types import Frame
from hydra_python.simulators.habitat import HabitatInterface

# Habitat: Y up, camera -Z forward. Hydra: Z up, optical camera +Z forward.
WORLD_T_HABITAT = np.array(
    [[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]]
)
GL_T_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


def optical_pose(habitat_T_camera):
    return WORLD_T_HABITAT @ habitat_T_camera @ GL_T_OPTICAL


class HabitatReader:
    def __init__(self, scene):
        import hydra_python as hydra

        self.scene = scene
        opts = scene.options
        self.annotation_depth_tolerance_m = float(
            opts.get("annotation_depth_tolerance_m", 0.0)
        )
        if (
            not np.isfinite(self.annotation_depth_tolerance_m)
            or self.annotation_depth_tolerance_m < 0
        ):
            raise ValueError(
                "Annotation depth tolerance must be finite and nonnegative"
            )

        depth_source = opts.get("depth_source", "rendered")
        if self.annotation_depth_tolerance_m and depth_source != "rendered":
            raise ValueError(
                "Annotation depth consistency requires rendered RGB-D depth"
            )

        hovsg = opts.get("trajectory", {}).get("type") == "hovsg"
        self.interface = HabitatInterface(
            opts["mesh"],
            dataset_config=Path(opts["dataset_config"]).resolve(),
            width=opts.get("width", 1080 if hovsg else 640),
            height=opts.get("height", 720 if hovsg else 480),
            hfov=opts.get("hfov", 90.0),
            gpu_device_id=opts.get("gpu_device_id", 0),
            enable_physics=False,
            semantic_mapping=opts.get("semantic_mapping", {}),
            category_mapping=opts.get("category_mapping"),
            depth_source=depth_source,
        )
        self.camera = hydra.make_camera(**self.interface.sensor)

    def close(self):
        self.interface.close()

    def __iter__(self):
        opts = self.scene.options
        fps = opts.get("trajectory", {}).get("fps", 5.0)
        for index, raw in enumerate(opts["resolved_trajectory"]):
            pose = np.asarray(raw, dtype=float)
            self.interface.set_sensor_pose(pose)
            instances = np.asarray(self.interface.instances, dtype=np.int32)
            instances = np.where(instances >= 0, instances + 1, 0)
            labels = self.interface.labels
            depth = np.array(self.interface.depth, dtype=np.float32)
            if self.annotation_depth_tolerance_m:
                annotation_depth = self.interface.semantic_depth
                valid = (
                    np.isfinite(annotation_depth)
                    & (annotation_depth > 0)
                    & np.isclose(
                        depth,
                        annotation_depth,
                        rtol=0,
                        atol=self.annotation_depth_tolerance_m,
                    )
                )
                instances = np.where(valid, instances, 0)
                if labels is not None:
                    labels = np.where(valid, labels, 0)

            yield Frame(
                source_id=str(index),
                timestamp_ns=round(index * 1e9 / fps),
                world_T_body=optical_pose(pose),
                rgb=self.interface.rgb.copy(),
                depth=depth,
                labels=labels,
                instances=instances,
            )


def sample_path(
    points,
    *,
    step_m=0.2,
    max_distance_m=300.0,
    max_frames=2000,
    sensor_height_m=1.5,
    start=None,
):
    """Sample camera poses along a polyline within distance and frame budgets."""
    if step_m <= 0 or max_distance_m <= 0 or max_frames <= 0:
        raise ValueError(
            "Trajectory step, distance, and frame budgets must be positive"
        )

    poses = []
    distance = 0.0
    previous = start
    for origin, end in zip(points[:-1], points[1:]):
        vector = np.asarray(end) - origin
        length = np.linalg.norm(vector)
        if length < 1e-6:
            continue

        yaw = np.arctan2(-vector[0], -vector[2])
        rotation = Rotation.from_euler("y", yaw).as_matrix()
        for offset in np.arange(0.0, length, step_m):
            if len(poses) >= max_frames or distance >= max_distance_m:
                return poses, distance

            position = np.asarray(origin) + vector * (offset / length)
            if previous is not None:
                delta = position - previous
                increment = np.linalg.norm(delta)
                available = max_distance_m - distance
                if increment > available:
                    position = previous + delta * (available / increment)
                    increment = available

                distance += increment

            pose = np.eye(4)
            pose[:3, :3] = rotation
            pose[:3, 3] = position + [0, sensor_height_m, 0]
            poses.append(pose.tolist())
            previous = position

    return poses, distance


def _shortest_path(pathfinder, start, end):
    import habitat_sim

    path = habitat_sim.ShortestPath()
    path.requested_start = start
    path.requested_end = end
    return path if pathfinder.find_path(path) else None


def _path_frame_count(points, step_m):
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    return int(np.ceil(lengths / step_m).sum())


def seeded_route(pathfinder, options, island):
    """Greedy coverage of sampled viewpoints within one connected navigable island."""
    pathfinder.seed(int(options.get("seed", 0)))
    targets = np.array(
        [
            pathfinder.get_random_navigable_point(island_index=island)
            for _ in range(options.get("viewpoints", 64))
        ]
    )
    targets = targets[np.isfinite(targets).all(axis=1)]
    if not len(targets):
        raise ValueError("No navigable viewpoints")

    step = options.get("step_m", 0.2)
    distance_limit = options.get("max_distance_m", 300.0)
    frame_limit = options.get("max_frames", 2000)
    sensor_height = options.get("sensor_height_m", 1.5)
    return_to_start = options.get("return_to_start", False)
    if step <= 0 or distance_limit <= 0 or frame_limit <= 0:
        raise ValueError(
            "Trajectory step, distance, and frame budgets must be positive"
        )

    current = targets[0]
    visited = [current.copy()]
    poses = []
    distance = 0.0
    remaining = list(targets[1:])
    while remaining and len(poses) < frame_limit and distance < distance_limit:
        scores = [min(np.linalg.norm(p - v) for v in visited) for p in remaining]
        target = remaining.pop(int(np.argmax(scores)))
        path = _shortest_path(pathfinder, current, target)
        if path is None:
            continue

        reserve_distance = 0.0
        reserve_frames = 0
        if return_to_start:
            home = _shortest_path(pathfinder, target, targets[0])
            if home is None:
                continue

            # Leave slack for joining sampled legs, which omit segment endpoints.
            reserve_distance = home.geodesic_distance + step
            reserve_frames = _path_frame_count(home.points, step) + 2
            forward_frames = _path_frame_count(path.points, step)
            if (
                distance + path.geodesic_distance + reserve_distance > distance_limit
                or len(poses) + forward_frames + reserve_frames > frame_limit
            ):
                continue

        segment, increment = sample_path(
            path.points,
            step_m=step,
            max_distance_m=distance_limit - distance - reserve_distance,
            max_frames=frame_limit - len(poses) - reserve_frames,
            sensor_height_m=sensor_height,
            start=visited[-1] if poses else None,
        )
        poses.extend(segment)
        distance += increment
        visited.extend(np.asarray(p)[:3, 3] - [0, sensor_height, 0] for p in segment)
        current = np.asarray(path.points[-1])

    if poses and return_to_start:
        home = _shortest_path(pathfinder, current, targets[0])
        if home is None:
            raise ValueError("Unable to return to the trajectory's starting point")

        segment, _ = sample_path(
            home.points,
            step_m=step,
            max_distance_m=distance_limit - distance,
            max_frames=frame_limit - len(poses),
            sensor_height_m=sensor_height,
            start=visited[-1],
        )
        poses.extend(segment)

    if not poses:
        raise ValueError("Trajectory planning produced no frames")

    return poses


def _resolve_supplied_trajectory(scene, options):
    path = Path(options["poses"]).resolve()
    poses = np.loadtxt(path, ndmin=2).reshape(-1, 4, 4)
    convention = options.get(
        "convention", "habitat-camera" if options["type"] == "hovsg" else None
    )
    if convention == "world-optical":
        poses = np.linalg.inv(WORLD_T_HABITAT) @ poses @ GL_T_OPTICAL
    elif convention != "habitat-camera":
        raise ValueError(
            "Supplied poses require convention: world-optical or habitat-camera"
        )

    return replace(
        scene,
        options={
            **scene.options,
            "resolved_trajectory": poses.tolist(),
            "trajectory": {**options, "poses": str(path)},
        },
    )


def resolve_trajectories(scene):
    """Resolve supplied/HOV-SG poses, or create one task per eligible island."""
    options = scene.options.get("trajectory", {"type": "seeded"})
    if options.get("fps", 5.0) <= 0:
        raise ValueError("Trajectory frame rate must be positive")

    kind = options["type"]
    if kind in ("hovsg", "supplied"):
        yield _resolve_supplied_trajectory(scene, options)
        return

    if kind != "seeded":
        raise ValueError(f"Unknown trajectory source: {kind}")

    reader = HabitatReader(scene)
    try:
        nav = reader.interface.sim.pathfinder
        if not nav.is_loaded:
            raise ValueError("Scene has no loaded navigation mesh")

        islands = options.get("islands", range(nav.num_islands))
        for island in islands:
            if nav.island_area(island) < options.get("min_island_area_m2", 5.0):
                continue

            poses = seeded_route(nav, options, island)
            yield replace(
                scene,
                options={
                    **scene.options,
                    "resolved_trajectory": poses,
                    "trajectory": {**options, "islands": [island]},
                },
            )
    finally:
        reader.close()
