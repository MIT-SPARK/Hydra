"""Freeze whole-island Habitat coverage routes with supplemental stair views."""

import json
import math
from pathlib import Path

import habitat_sim
import numpy as np
from corpus import ROOT, InputUnavailable, atomic_json, digest
from hydra_python.datasets.readers.habitat import HabitatReader, sample_path
from hydra_python.datasets.types import SceneSpec
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def _view(pose, yaw=0, pitch=0):
    result = np.array(pose)
    result[:3, :3] = (
        pose[:3, :3]
        @ Rotation.from_euler("y", yaw, degrees=True).as_matrix()
        @ Rotation.from_euler("x", pitch, degrees=True).as_matrix()
    )
    return result


def _station(point):
    pose = np.eye(4)
    pose[:3, 3] = point + [0, 1.5, 0]
    result = [
        _view(pose, yaw, pitch) for yaw in (0, 90, 180, 270) for pitch in (0, -35)
    ]
    result.append(_view(pose, 0, -65))
    return result


def _cover(nav, island):
    area = float(nav.island_area(island))
    nav.seed(42 + island)
    sample_count = max(512, min(100000, math.ceil(area * 8)))
    samples = np.asarray(
        [
            nav.get_random_navigable_point(island_index=island)
            for _ in range(sample_count)
        ]
    )
    samples = samples[np.isfinite(samples).all(axis=1)]
    if not len(samples):
        raise InputUnavailable("Navigation island has no finite viewpoints")

    cells = np.floor(samples / [1.5, 0.75, 1.5]).astype(int)
    _, indices = np.unique(cells, axis=0, return_index=True)
    targets = samples[indices]
    targets = targets[np.lexsort((targets[:, 2], targets[:, 0], targets[:, 1]))]
    current = targets[0]
    remaining = targets[1:]
    poses = _station(current)
    distance = 0.0
    missed = []
    stair_views = 0
    while len(remaining):
        index = int(np.linalg.norm(remaining - current, axis=1).argmin())
        target = remaining[index]
        remaining = np.delete(remaining, index, axis=0)
        path = habitat_sim.ShortestPath()
        path.requested_start = current.astype(np.float32)
        path.requested_end = target.astype(np.float32)
        if not nav.find_path(path):
            missed.append(target.tolist())
            continue

        route = np.asarray(path.points)
        frame_budget = max(10, math.ceil(path.geodesic_distance / 0.2) + len(route) + 5)
        moving, _ = sample_path(
            route,
            step_m=0.2,
            max_distance_m=max(1, path.geodesic_distance + 1),
            max_frames=frame_budget,
            sensor_height_m=1.5,
        )
        previous = current
        for raw in moving:
            pose = np.array(raw)
            floor = pose[:3, 3] - [0, 1.5, 0]
            poses.extend([_view(pose), _view(pose, 0, -35)])
            if abs(float(floor[1] - previous[1])) > 0.03:
                poses.extend(
                    [_view(pose, 0, -60), _view(pose, -45, -50), _view(pose, 45, -50)]
                )
                stair_views += 3

            previous = floor

        poses.extend(_station(target))
        distance += float(path.geodesic_distance)
        current = target

    poses = np.asarray(poses)
    if not np.isfinite(poses).all():
        raise ValueError("Coverage route contains nonfinite poses")

    proximity = cKDTree(poses[:, :3, 3] - [0, 1.5, 0]).query(samples)[0]
    return poses, {
        "island": island,
        "area_m2": area,
        "stations": len(targets),
        "frames": len(poses),
        "distance_m": distance,
        "extra_stair_views": stair_views,
        "unreachable_targets": missed,
        "sample_proximity_within_1_5_m": float(np.mean(proximity <= 1.5)),
        "definition": "Spatial coverage diagnostic, not measured visibility coverage. All sampled 1.5 m XZ / 0.75 m height cells receive a station; continuous 20 cm path sampling connects stations. Station yaw views cover four directions with 0/-35 pitches and an additional -65 degree ground view. Height-changing movement adds the frozen side/down stair views.",
    }


def scenes_for(job, options):
    """Return frozen scene specifications for every eligible connected island."""
    scene = job["scene"]
    directory = ROOT / "trajectories" / scene["dataset"] / scene["scene_id"]
    saved = directory / "scenes.json"
    if saved.exists():
        record = json.loads(saved.read_text())
        for row in record["routes"]:
            assert digest(row["poses_path"]) == row["poses_sha256"]

        return record["scenes"]

    directory.mkdir(parents=True, exist_ok=True)
    base = {
        "dataset": scene["dataset"],
        "path": scene["path"],
        "scene_id": scene["scene_id"],
        "options": {**options, "mesh": scene["mesh"]},
    }
    reader = HabitatReader(SceneSpec(**base))
    try:
        semantic = reader.interface.sim.semantic_scene
        if job["mode"] == "annotations" and (
            semantic is None or not any(obj is not None for obj in semantic.objects)
        ):
            raise InputUnavailable(
                "GT semantic objects could not be loaded from the Habitat scene"
            )

        nav = reader.interface.sim.pathfinder
        local_nav = Path(scene["path"]) / (Path(scene["mesh"]).stem + ".navmesh")
        if local_nav.exists():
            if not nav.load_nav_mesh(str(local_nav)):
                raise InputUnavailable("Existing navigation mesh could not be loaded")

        recomputed = not nav.is_loaded
        if recomputed:
            settings = habitat_sim.NavMeshSettings()
            settings.set_defaults()
            settings.agent_radius = 0.1
            settings.agent_height = 1.5 if scene["dataset"] == "mp3d" else 1.2
            settings.agent_max_climb = 0.2
            if not reader.interface.sim.recompute_navmesh(nav, settings):
                raise InputUnavailable("No navigation mesh could be generated")

        nav_path = directory / "navigation.navmesh"
        nav.save_nav_mesh(str(nav_path))
        areas = [float(nav.island_area(index)) for index in range(nav.num_islands)]
        islands = sorted(
            (index for index, area in enumerate(areas) if area >= 5),
            key=lambda index: -areas[index],
        )
        if not islands:
            raise InputUnavailable("No navigable component reaches the 5 m2 minimum")

        scenes = []
        routes = []
        for island in islands:
            poses, summary = _cover(nav, island)
            path = directory / ("island-" + str(island) + ".txt")
            np.savetxt(path, poses.reshape(-1, 16))
            summary.update(poses_path=str(path), poses_sha256=digest(path))
            routes.append(summary)
            task_scene = {
                **base,
                "options": {
                    **base["options"],
                    "resolved_trajectory": poses.tolist(),
                    "trajectory": {
                        "type": "supplied",
                        "fps": 5.0,
                        "poses": str(path),
                        "convention": "habitat-camera",
                        "seed": 42,
                        "island": island,
                    },
                },
            }
            scenes.append(task_scene)

        settings = nav.nav_mesh_settings
        record = {
            "scenes": scenes,
            "routes": routes,
            "planner_sha256": digest(Path(__file__)),
            "navmesh_path": str(nav_path),
            "navmesh_sha256": digest(nav_path),
            "navmesh_recomputed": recomputed,
            "navigation_agent": {
                name: getattr(settings, name)
                for name in (
                    "agent_height",
                    "agent_radius",
                    "agent_max_climb",
                    "cell_height",
                    "cell_size",
                )
            },
            "excluded_small_islands": [
                {"island": index, "area_m2": area}
                for index, area in enumerate(areas)
                if area < 5
            ],
            "total_navigable_area_m2": sum(areas),
            "retained_navigable_area_m2": sum(areas[index] for index in islands),
        }
        atomic_json(saved, record)
        return scenes
    finally:
        reader.close()
