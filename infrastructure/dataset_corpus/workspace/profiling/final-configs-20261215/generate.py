"""Export complete dataset-run configurations with uniform traversability places."""

import copy
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[1]
DESTINATION = WORKSPACE / "src/hydra/hydra/config/dataset_runs"


def _load_tasks(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def _dataset(dataset, original, mode):
    options = copy.deepcopy(original["scene"]["options"])
    for key in ("mesh", "resolved_trajectory", "trajectory", "labels", "instances"):
        options.pop(key, None)

    scenes = {
        "mp3d": ["1LXtFkjw3qL", "S9hNv5qa7GM"],
        "hm3d": ["00843-DYehNKdT76V", "00862-LT9Jq6dN3Ea"],
        "scannet": ["scene0069_00", "scene0000_00"],
        "3rscan": [
            "5630cfd8-12bf-2860-8773-e3dde9da2aff",
            "00d42bed-778d-2ac6-86a7-0e0e5f5f5660",
        ],
    }[dataset]
    roots = {
        "mp3d": "/mnt/mirrors/mp3d",
        "hm3d": "/mnt/mirrors/hm3d",
        "scannet": "/mnt/mirrors/ScanNet/scans",
        "3rscan": "/mnt/mirrors/3RSCAN",
    }
    if dataset in ("mp3d", "hm3d"):
        options["trajectory"] = {
            "type": "supplied",
            "fps": 5.0,
            "convention": "habitat-camera",
            "poses": str(
                WORKSPACE
                / "profiling/stair-connectivity-20261215/{scene_id}.stair-sweep.txt"
            ),
        }
        if dataset == "hm3d":
            options["dataset_config"] = str(
                DESTINATION / "hm3d-mirror.scene_dataset_config.json"
            )

    if dataset == "scannet":
        options["image_stride"] = 1
        if mode == "annotations":
            for key, suffix in (("labels", "label"), ("instances", "instance")):
                options[key] = (
                    roots[dataset] + "/{scene_id}/{scene_id}_2d-" + suffix + "-filt.zip"
                )

    if dataset == "3rscan" and mode == "annotations":
        options.update(annotation_source="mesh", annotation_tolerance_m=0.075)

    return {
        "type": dataset,
        "root": roots[dataset],
        "scenes": scenes,
        "options": options,
    }


def main():
    """Write eight self-contained profiles and the local HM3D stage definition."""
    DESTINATION.mkdir(parents=True, exist_ok=True)
    pilot = _load_tasks(WORKSPACE / "profiling/graph-tuning-20261214/final-tasks.jsonl")
    stairs = _load_tasks(
        WORKSPACE / "profiling/stair-connectivity-20261215/tasks.jsonl"
    )
    learned = yaml.safe_load(
        (
            WORKSPACE / "profiling/learned-objects-20261215/learned-3rscan.yaml"
        ).read_text()
    )
    base = copy.deepcopy(stairs[14]["hydra"])
    base["paths"] = ["khronos"]
    base["frontend"]["traversability_places"].pop("sinks")
    base["frontend"].update(no_packet_collation=True, max_input_queue_size=5)
    base["active_window"]["max_input_queue_size"] = 5
    base["active_window"]["volumetric_map"]["truncation_distance"] = 0.3
    base["frontend"]["traversability_places"]["estimator"].update(
        clearance_start_m=0.2, clearance_radius_m=0.0, min_clearance_fraction=0.5
    )
    base["frontend"]["keyframe_selector"].update(
        log_keyframes=True, save_fields=["color", "depth"], block_on_full_queue=True
    )
    for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
        original = next(
            task
            for task in pilot
            if task["scene"]["dataset"] == dataset
            and task["semantics"]["type"] == "annotations"
        )
        for mode in ("annotations", "learned"):
            pipeline = copy.deepcopy(base)
            active = pipeline["active_window"]
            active["object_detector"]["instance_filter"] = copy.deepcopy(
                original["hydra"]["active_window"]["object_detector"]["instance_filter"]
            )
            semantics = copy.deepcopy(original["semantics"])
            if mode == "learned":
                active["tracker"] = copy.deepcopy(
                    learned["hydra"]["active_window"]["tracker"]
                )
                active["object_extractor"] = copy.deepcopy(
                    learned["hydra"]["active_window"]["object_extractor"]
                )
                active["object_extractor"].pop("verbosity", None)
                pipeline["backend"]["update_functors"]["objects"] = copy.deepcopy(
                    learned["hydra"]["backend"]["update_functors"]["objects"]
                )
                semantics = copy.deepcopy(learned["semantics"])
                semantics.pop("preprocessing")
                semantics.update(upright=True, mask_overlap_policy="confidence")
                if dataset == "scannet":
                    names = {
                        row["label"]: row["name"]
                        for row in original["labelspace"]["label_names"]
                    }
                    ids = original["labelspace"]["object_labels"]
                    semantics["model"]["text_prompt"] = [
                        "refrigerator"
                        if label == 24
                        else "furniture"
                        if label == 39
                        else names[label]
                        for label in ids
                    ]
                    semantics["label_ids"] = ids

            config = {
                "datasets": [_dataset(dataset, original, mode)],
                "hydra": pipeline,
                "labelspace": copy.deepcopy(original["labelspace"]),
                "semantics": [semantics],
                "embeddings": copy.deepcopy(original["embeddings"]),
            }
            name = dataset + "-" + mode + ".yaml"
            header = "# Complete dataset-run profile for this workspace and /mnt/mirrors.\n# Places share the same support-topology settings across all eight profiles.\n"
            (DESTINATION / name).write_text(
                header
                + yaml.safe_dump(
                    config, sort_keys=False, default_flow_style=None, width=100
                )
            )
            print(name)

    stage = {
        "stages": {
            "default_attributes": {
                "shader_type": "flat",
                "up": [0, 0, 1],
                "front": [0, 1, 0],
                "origin": [0, 0, 0],
                "semantic_descriptor_filename": "%%CONFIG_NAME_AS_ASSET_FILENAME%%.semantic.txt",
                "semantic_asset": "%%CONFIG_NAME_AS_ASSET_FILENAME%%.semantic.glb",
                "has_semantic_textures": True,
            },
            "paths": {".glb": ["/mnt/mirrors/hm3d/*/*.glb"]},
        },
        "objects": {},
        "light_setups": {},
        "scene_instances": {},
    }
    (DESTINATION / "hm3d-mirror.scene_dataset_config.json").write_text(
        json.dumps(stage, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
