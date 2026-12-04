"""Headless Habitat rendering and resolved, reproducible camera trajectories."""

from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from hydra_python.datasets.readers.common import remap_labels
from hydra_python.datasets.types import Frame

# Habitat: Y up, camera -Z forward. Hydra: Z up, optical camera +Z forward.
WORLD_T_HABITAT = np.array(
    [[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]]
)
GL_T_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


def optical_pose(habitat_T_camera):
    return WORLD_T_HABITAT @ habitat_T_camera @ GL_T_OPTICAL


class HabitatReader:
    def __init__(self, scene):
        import habitat_sim

        import hydra_python as hydra

        self.scene = scene
        opts = scene.options
        trajectory = opts.get("trajectory", {"type": "seeded"})
        reference = trajectory["type"] == "hovsg"
        width = opts.get("width", 1080 if reference else 640)
        height = opts.get("height", 720 if reference else 480)
        hfov = opts.get("hfov", 90.0)
        if min(width, height) <= 0 or not 0 < hfov < 180:
            raise ValueError("Expected positive dimensions and 0 < HFOV < 180")

        focal = width / (2 * np.tan(np.deg2rad(hfov) / 2))
        self.camera = hydra.make_camera(
            focal, focal, width / 2, height / 2, width, height
        )
        sim = habitat_sim.SimulatorConfiguration()
        sim.scene_id = str(Path(opts["mesh"]).resolve())
        sim.scene_dataset_config_file = str(Path(opts["dataset_config"]).resolve())
        sim.enable_physics = False
        sim.gpu_device_id = opts.get("gpu_device_id", 0)
        specs = []
        for name, kind in [
            ("rgb", habitat_sim.SensorType.COLOR),
            ("depth", habitat_sim.SensorType.DEPTH),
            ("semantic", habitat_sim.SensorType.SEMANTIC),
        ]:
            spec = habitat_sim.CameraSensorSpec()
            spec.uuid = name
            spec.sensor_type = kind
            spec.resolution = [height, width]
            spec.hfov = hfov
            spec.position = [0.0, 0.0, 0.0]
            specs.append(spec)

        agent = habitat_sim.agent.AgentConfiguration()
        agent.sensor_specifications = specs
        self.sim = habitat_sim.Simulator(habitat_sim.Configuration(sim, [agent]))
        self.label_mapping = dict(opts.get("semantic_mapping", {}))
        if opts.get("category_mapping"):
            for obj in self.sim.semantic_scene.objects:
                if obj is not None:
                    label = opts["category_mapping"].get(obj.category.name(), 0)
                    self.label_mapping[int(obj.id.rsplit("_", 1)[-1])] = label

    def close(self):
        self.sim.close()

    def __iter__(self):
        import habitat_sim
        import quaternion

        opts = self.scene.options
        poses = opts["resolved_trajectory"]
        fps = opts.get("trajectory", {}).get("fps", 5.0)
        for index, raw in enumerate(poses):
            pose = np.asarray(raw, dtype=float)
            state = habitat_sim.AgentState()
            # Set absolute sensor poses, as HOV-SG does; do not add sensor height twice.
            for name in ("rgb", "depth", "semantic"):
                sensor = habitat_sim.SixDOFPose()
                sensor.position = pose[:3, 3]
                sensor.rotation = quaternion.from_rotation_matrix(pose[:3, :3])
                state.sensor_states[name] = sensor

            self.sim.get_agent(0).set_state(
                state, reset_sensors=False, infer_sensor_states=False
            )
            obs = self.sim.get_sensor_observations()
            labels = None
            if self.label_mapping:
                labels = remap_labels(obs["semantic"], self.label_mapping)

            yield Frame(
                str(index),
                round(index * 1e9 / fps),
                optical_pose(pose),
                np.asarray(obs["rgb"][..., :3]).copy(),
                np.asarray(obs["depth"], np.float32).copy(),
                labels,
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
            pose[:3, :3] = Rotation.from_euler("y", yaw).as_matrix()
            pose[:3, 3] = position + [0, sensor_height_m, 0]
            poses.append(pose.tolist())
            previous = position

    return poses, distance


def seeded_route(pathfinder, options, island):
    """Greedy coverage of sampled viewpoints within one connected navigable island."""
    import habitat_sim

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
        path = habitat_sim.ShortestPath()
        path.requested_start = current
        path.requested_end = target
        if not pathfinder.find_path(path):
            continue

        segment, increment = sample_path(
            path.points,
            step_m=step,
            max_distance_m=distance_limit - distance,
            max_frames=frame_limit - len(poses),
            sensor_height_m=options.get("sensor_height_m", 1.5),
            start=visited[-1] if poses else None,
        )
        poses.extend(segment)
        distance += increment
        visited.extend(
            np.asarray(p)[:3, 3] - [0, options.get("sensor_height_m", 1.5), 0]
            for p in segment
        )
        current = np.asarray(path.points[-1])

    if not poses:
        raise ValueError("Trajectory planning produced no frames")

    return poses


def resolve_trajectories(scene):
    """Resolve supplied/HOV-SG poses, or create one task per eligible island."""
    options = scene.options.get("trajectory", {"type": "seeded"})
    if options.get("fps", 5.0) <= 0:
        raise ValueError("Trajectory frame rate must be positive")

    kind = options["type"]
    if kind in ("hovsg", "supplied"):
        path = Path(options["poses"]).resolve()
        poses = np.loadtxt(path, ndmin=2).reshape(-1, 4, 4)
        convention = options.get(
            "convention", "habitat-camera" if kind == "hovsg" else None
        )
        if convention == "world-optical":
            poses = np.linalg.inv(WORLD_T_HABITAT) @ poses @ GL_T_OPTICAL
        elif convention != "habitat-camera":
            raise ValueError(
                "Supplied poses require convention: world-optical or habitat-camera"
            )

        yield replace(
            scene,
            options={
                **scene.options,
                "resolved_trajectory": poses.tolist(),
                "trajectory": {**options, "poses": str(path)},
            },
        )
        return

    if kind != "seeded":
        raise ValueError(f"Unknown trajectory source: {kind}")

    reader = HabitatReader(scene)
    try:
        nav = reader.sim.pathfinder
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
