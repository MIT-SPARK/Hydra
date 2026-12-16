"""Measure simulator floors and navigable islands for pilot selection."""

import json
from pathlib import Path

import habitat_sim
import numpy as np
from hydra_python.datasets.readers.habitat import HabitatReader
from hydra_python.datasets.types import SceneSpec

ROOT = Path("/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214")
records = []
for kind, name in [
    ("mp3d", "1LXtFkjw3qL"),
    ("mp3d", "17DRP5sb8fy"),
    ("hm3d", "00843-DYehNKdT76V"),
    ("hm3d", "00862-LT9Jq6dN3Ea"),
]:
    path = Path("/mnt/mirrors") / kind / name
    mesh = next(p for p in path.glob("*.glb") if ".semantic." not in p.name)
    config = Path("/mnt/mirrors/mp3d/mp3d.scene_dataset_config.json")
    if kind == "hm3d":
        config = ROOT / (name + ".scene_dataset_config.json")
        template = json.loads(
            Path("profiling/region-evaluation-validation/hm3d")
            .joinpath(name, "habitat.scene_dataset_config.json")
            .read_text()
        )
        config.write_text(json.dumps(template))

    reader = HabitatReader(
        SceneSpec(
            kind,
            str(path),
            name,
            {
                "mesh": str(mesh),
                "dataset_config": str(config),
                "width": 320,
                "height": 240,
                "gpu_device_id": 0,
                "category_mapping": {"floor": 2, "stairs": 16},
            },
        )
    )
    sim = reader.interface.sim
    nav = sim.pathfinder
    if not nav.is_loaded:
        settings = habitat_sim.NavMeshSettings()
        settings.set_defaults()
        settings.agent_radius = 0.1
        settings.agent_height = 1.2
        assert sim.recompute_navmesh(nav, settings)

    nav.save_nav_mesh(str(ROOT / (name + ".navmesh")))
    nav.seed(42)
    islands = []
    for i in range(nav.num_islands):
        if nav.island_area(i) < 5:
            continue

        points = np.array(
            [nav.get_random_navigable_point(island_index=i) for _ in range(500)]
        )
        islands.append(
            {
                "island": i,
                "area_m2": nav.island_area(i),
                "height_quantiles": np.quantile(
                    points[:, 1], [0, 0.05, 0.25, 0.5, 0.75, 0.95, 1]
                ).tolist(),
            }
        )

    objects = []
    for obj in sim.semantic_scene.objects:
        if obj is None:
            continue

        box = obj.aabb
        objects.append(
            {
                "id": obj.id,
                "category": obj.category.name(),
                "center": np.asarray(box.center()).tolist(),
                "sizes": np.asarray(box.size()).tolist(),
                "region": obj.region.id if obj.region else None,
            }
        )

    record = {
        "dataset": kind,
        "scene": name,
        "islands": sorted(islands, key=lambda r: -r["area_m2"]),
        "objects": objects,
    }
    (ROOT / (name + ".reference.json")).write_text(json.dumps(record, indent=2))
    print(
        kind,
        name,
        "islands",
        json.dumps(record["islands"][:8]),
        "objects",
        len(objects),
        flush=True,
    )
    records.append(record)
    reader.close()

(ROOT / "simulator_inventory.json").write_text(json.dumps(records, indent=2))
