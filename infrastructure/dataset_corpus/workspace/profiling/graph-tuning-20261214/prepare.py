"""Freeze pilots, full reference geometry, routes, and paired tuning settings."""

import copy
import json
import subprocess
from dataclasses import asdict
from pathlib import Path

import habitat_sim
import numpy as np
import yaml
from hydra_python.datasets.readers.habitat import seeded_route
from hydra_python.datasets.tasks import task_id
from hydra_python.datasets.types import SceneSpec
from references import (
    ROOT,
    build_hm3d_reference,
    build_three_rscan_reference,
    category_mapping,
)


def _source_heads():
    return {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ["hydra", "khronos", "spark_dsg", "semantic_inference"]
    }


def _pipeline(variant, labelspace, sensor_height):
    pipeline = yaml.safe_load(
        Path("src/hydra/hydra/config/datasets/mp3d_open_regions.yaml").read_text()
    )
    pipeline["default_num_threads"] = 4
    pipeline["save_raw_timing"] = True
    pipeline["map_window"]["max_radius_m"] = 10.0
    active = pipeline["active_window"]
    active["min_output_separation"] = 0.5
    active["object_detector"]["instance_filter"]["invalid"] = [
        i
        for i in range(labelspace["total_semantic_labels"])
        if i not in labelspace["object_labels"]
    ]
    active["tracker"].update(min_num_observations=3, min_voxel_hits=3, voxel_size=0.05)
    active["object_extractor"].update(
        min_object_volume=0.00001, only_largest_component=False
    )
    pipeline["frontend"]["traversability_places"] = {
        "type": "traversability",
        "layer": "PLACES",
        "estimator": {
            "type": "MultiSurfaceTraversabilityEstimator",
            "clearance_m": 1.2,
            "min_weight": 0.1,
        },
        "clustering": {
            "type": "RegionGrowingTraversabilityClustering",
            "max_radius": 0.8,
            "num_orientation_bins": 32,
            "support_height_below_body_m": sensor_height,
            "max_seed_height_difference_m": 0.75,
            "max_step_m": 0.25,
            "max_slope": 1.0,
            "max_height_variation_m": 0.2,
        },
    }
    pipeline["backend"]["update_functors"]["regions"]["clustering"][
        "score_threshold"
    ] = 0.09
    if variant == "coverage":
        pipeline["frontend"]["traversability_places"]["estimator"].update(
            clearance_m=0.8, clearance_radius_m=0.1
        )
        pipeline["frontend"]["traversability_places"]["clustering"].update(
            max_radius=1.2, max_slope=1.5
        )
        active["tracker"].update(min_num_observations=2, min_voxel_hits=2)
        pipeline["backend"]["update_functors"]["regions"]["clustering"].update(
            max_delta=0.04, score_threshold=0.15
        )
    elif variant == "precision":
        pipeline["frontend"]["traversability_places"]["estimator"].update(
            clearance_radius_m=0.15, min_clearance_fraction=0.7
        )
        active["tracker"].update(
            min_num_observations=5, min_voxel_hits=5, min_semantic_iou=0.2
        )
        pipeline["backend"]["update_functors"]["regions"]["clustering"].update(
            max_delta=0.01, score_threshold=0.21
        )

    if variant == "geometry":
        settings = json.loads(
            ROOT.parent.joinpath("objects/selected_shape_config.json").read_text()
        )
        settings.pop("verbosity", None)
        active["object_extractor"].update(settings)

    return pipeline


def main():
    """Create content-addressed tasks sharing exact routes and observation budgets."""
    ROOT.joinpath("cache").mkdir(exist_ok=True)
    base = yaml.safe_load(Path("profiling/mp3d/pilot.yaml").read_text())
    mp_labels = copy.deepcopy(base["labelspace"])
    mp_labels["invalid_labels"] = []
    mapping = category_mapping(mp_labels)
    mapping["counter"] = 26
    originals = [
        json.loads(line)
        for line in Path("profiling/benchmarks/clean-20261207T182053Z/manifest.jsonl")
        .read_text()
        .splitlines()
    ]
    scan_base = next(t for t in originals if t["scene"]["dataset"] == "scannet")
    scan_labels = scan_base["labelspace"]
    scan_labels["surface_places_labels"] = [2]
    sources = _source_heads()
    pilot_names = [
        ("mp3d", "1LXtFkjw3qL"),
        ("hm3d", "00843-DYehNKdT76V"),
        ("scannet", "scene0069_00"),
        ("3rscan", "5630cfd8-12bf-2860-8773-e3dde9da2aff"),
    ]
    control_names = [
        ("mp3d", "17DRP5sb8fy"),
        ("hm3d", "00862-LT9Jq6dN3Ea"),
        ("scannet", "scene0000_00"),
        ("3rscan", "00d42bed-778d-2ac6-86a7-0e0e5f5f5660"),
    ]
    tasks = []
    inventory = []
    for kind, name in pilot_names + control_names:
        labelspace = scan_labels if kind == "scannet" else mp_labels
        options = {"fps": 30.0, "max_range_m": 5.0}
        expected_frames = None
        if kind in ("mp3d", "hm3d"):
            path = Path("/mnt/mirrors") / kind / name
            options.update(
                mesh=str(
                    next(p for p in path.glob("*.glb") if ".semantic." not in p.name)
                ),
                dataset_config=str(ROOT / (name + ".scene_dataset_config.json"))
                if kind == "hm3d"
                else "/mnt/mirrors/mp3d/mp3d.scene_dataset_config.json",
                category_mapping=mapping,
                width=320,
                height=240,
                gpu_device_id=0,
                annotation_depth_tolerance_m=0.05,
            )
            if kind == "hm3d":
                build_hm3d_reference(name, mapping)

            nav = habitat_sim.PathFinder()
            assert nav.load_nav_mesh(str(ROOT / (name + ".navmesh")))
            island = max(range(nav.num_islands), key=nav.island_area)
            trajectory = {
                "type": "seeded",
                "seed": 42,
                "fps": 5.0,
                "step_m": 0.2,
                "viewpoints": 96,
                "max_distance_m": 500.0,
                "max_frames": 2200,
                "sensor_height_m": 1.5,
                "return_to_start": True,
                "islands": [island],
            }
            poses = seeded_route(nav, trajectory, island)
            options.update(trajectory=trajectory, resolved_trajectory=poses)
            expected_frames = len(poses)
            heights = np.asarray(poses)[:, 1, 3]
            inventory.append(
                {
                    "dataset": kind,
                    "scene": name,
                    "route_frames": len(poses),
                    "camera_z_min": float(heights.min()),
                    "camera_z_max": float(heights.max()),
                    "island": island,
                    "island_area_m2": nav.island_area(island),
                }
            )
        elif kind == "scannet":
            path = Path("/mnt/mirrors/ScanNet/scans") / name
            options.update(
                stride=5,
                image_stride=2,
                labels=str(path / (name + "_2d-label-filt.zip")),
                instances=str(path / (name + "_2d-instance-filt.zip")),
            )
        else:
            path = Path("/mnt/mirrors/3RSCAN") / name
            options.update(category_mapping=mapping, stride=1)
            info = build_three_rscan_reference(name, mapping)
            inventory.append(
                {
                    "dataset": kind,
                    "scene": name,
                    "floor_z_quantiles": info["floor_z_quantiles"],
                    "multi_floor_confirmed": False,
                }
            )

        for variant in ["baseline", "coverage", "precision", "geometry"]:
            for semantic in ["annotations", "yoloe"]:
                semantics = {"type": semantic}
                if semantic == "annotations" and kind == "scannet":
                    semantics = scan_base["semantics"]
                elif semantic == "yoloe":
                    names = [
                        row for row in labelspace["label_names"] if row["label"] > 0
                    ]
                    semantics = {
                        "type": "yoloe",
                        "model": {
                            "model_name": "/home/ubuntu/.semantic_inference/yoloe-26m-seg.pt",
                            "text_prompt": [
                                row["name"].replace("_", " ") for row in names
                            ],
                            "confidence_threshold": 0.25,
                        },
                        "label_ids": [row["label"] for row in names],
                        "device": "cuda",
                    }

                pipeline = _pipeline(variant, labelspace, 1.5)
                pipeline["active_window"]["tracker"]["preassociate_by_id"] = (
                    semantic == "annotations"
                )
                task = {
                    "scene": asdict(SceneSpec(kind, str(path), name, options)),
                    "hydra": pipeline,
                    "semantics": semantics,
                    "labelspace": labelspace,
                    "embeddings": {
                        **base["embeddings"],
                        "device": "cuda",
                        "prompt_template": "a photo of a {name}.",
                    },
                    "evaluation": {
                        "floor_labels": [3] if kind == "scannet" else [2, 16],
                        "object_bounds": True,
                        "object_stride": 4,
                        "object_surface_resolution": 0.05,
                    },
                    "provenance": {
                        "sources": sources,
                        "variant": variant,
                        "split": "tuning"
                        if (kind, name) in pilot_names
                        else "validation",
                        "study": ROOT.name,
                        "expected_frames": expected_frames,
                        "3rscan_annotations": "Nearest annotated mesh vertex within 7.5 cm"
                        if kind == "3rscan"
                        else None,
                    },
                }
                if kind == "hm3d":
                    task["evaluation"]["regions"] = {
                        "reference": str(ROOT / (name + ".scene_info.json"))
                    }

                if variant == "geometry":
                    task["provenance"]["motivation"] = (
                        "Check inflated object extents with retained subvoxel samples, projective consistency, and 2.5% coordinate-tail trimming"
                    )

                task["task_id"] = task_id(task)
                tasks.append(copy.deepcopy(task))

    (ROOT / "tasks.jsonl").write_text(
        "".join(json.dumps(task) + "\n" for task in tasks)
    )
    (ROOT / "pilot_selection.json").write_text(json.dumps(inventory, indent=2))
    (ROOT / "category_mapping.json").write_text(json.dumps(mapping, indent=2))
    print("Prepared", len(tasks), "paired tasks", flush=True)


if __name__ == "__main__":
    main()
