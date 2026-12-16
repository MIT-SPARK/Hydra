"""Choose a disjoint multi-floor stair route without graph performance scores."""

import copy
import json
import sys
from pathlib import Path

import habitat_sim
import numpy as np
from hydra_python.datasets.readers.habitat import HabitatReader, sample_path
from hydra_python.datasets.types import SceneSpec
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"


def main():
    """Freeze a two-floor transfer trajectory before selecting tuning results."""
    destination = ROOT / (sys.argv[1] if len(sys.argv) > 1 else "transfer_route.json")
    if destination.exists():
        print("REUSE_TRANSFER_ROUTE")
        return

    template = next(
        json.loads(line)
        for line in (ROOT / "tasks.jsonl").read_text().splitlines()
        if json.loads(line)["scene"]["dataset"] == "mp3d"
    )
    candidates = json.loads((ROOT / "transfer_candidates.json").read_text())
    used = {
        json.loads(line)["scene"]["scene_id"]
        for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    }
    for candidate in candidates:
        if candidate["scene"] in used or abs(np.diff(candidate["heights"])[0]) < 1.5:
            continue

        name = candidate["scene"]
        scene = copy.deepcopy(template["scene"])
        scene.update(scene_id=name, path="/mnt/mirrors/mp3d/" + name)
        scene["options"]["mesh"] = scene["path"] + "/" + name + ".glb"
        reader = HabitatReader(SceneSpec(**scene))
        try:
            nav = reader.interface.sim.pathfinder
            if not nav.is_loaded:
                settings = habitat_sim.NavMeshSettings()
                settings.set_defaults()
                settings.agent_radius = 0.1
                settings.agent_height = 1.2
                assert reader.interface.sim.recompute_navmesh(nav, settings)

            nav.seed(42)
            island = max(range(nav.num_islands), key=nav.island_area)
            points = np.array(
                [
                    nav.get_random_navigable_point(island_index=island)
                    for _ in range(512)
                ]
            )
            heights = np.quantile(points[:, 1], [0.1, 0.9])
            if heights[1] - heights[0] < 1.5:
                continue

            lower = points[np.abs(points[:, 1] - heights[0]) < 0.25][:24]
            upper = points[np.abs(points[:, 1] - heights[1]) < 0.25][:24]
            paths = []
            for first in lower:
                for second in upper:
                    path = habitat_sim.ShortestPath()
                    path.requested_start = first
                    path.requested_end = second
                    if nav.find_path(path):
                        paths.append(path)

            if not paths:
                continue

            route = np.asarray(
                min(paths, key=lambda path: path.geodesic_distance).points
            )
            poses = []
            for polyline in (route, route[::-1]):
                sampled, _ = sample_path(
                    polyline, step_m=0.1, max_frames=2000, sensor_height_m=1.5
                )
                for raw in sampled:
                    for pitch in (0, -30, -60):
                        pose = np.array(raw)
                        pose[:3, :3] = (
                            pose[:3, :3]
                            @ Rotation.from_euler("x", pitch, degrees=True).as_matrix()
                        )
                        poses.append(pose.tolist())

            nav.save_nav_mesh(str(PILOT / (name + ".navmesh")))
            scene["options"].update(
                resolved_trajectory=poses,
                trajectory={
                    "type": "frozen-stair-transfer",
                    "fps": 5.0,
                    "seed": 42,
                    "sensor_height_m": 1.5,
                    "step_m": 0.1,
                },
            )
            destination.write_text(
                json.dumps(
                    {
                        "scene": scene,
                        "selection": candidate,
                        "definition": "First deterministic hash-ranked scene with two declared levels at least 1.5 m apart and a connected two-level largest navmesh island; shortest of sampled cross-floor paths, traversed both directions with 0/-30/-60 degree views. No generated graph scores used.",
                        "route_floor_positions": route.tolist(),
                        "frames": len(poses),
                    },
                    indent=2,
                )
                + "\n"
            )
            print(
                "FROZEN_TRANSFER",
                name,
                len(poses),
                "frames",
                "height_range",
                heights.tolist(),
                flush=True,
            )
            return
        finally:
            reader.close()

    raise RuntimeError("No connected two-floor transfer scene found")


if __name__ == "__main__":
    main()
