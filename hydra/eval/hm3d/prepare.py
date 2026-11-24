#!/usr/bin/env python3
"""Prepare HOV-SG observations and Hydra reconstructions for region evaluation.

Rendering runs in the Habitat-Sim environment; reconstruction runs in the sourced
Hydra environment. Both stages write reusable, resumable scene artifacts.
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from benchmark import load_config
from hm3d import (
    HABITAT_TO_HYDRA,
    SCENES,
    digest,
    frame_paths,
    ground_truth,
    optical_pose,
    read_poses,
    render,
    scene_paths,
    vocabulary,
)
from PIL import Image


def hydra_config(output, place_source="gvd", camera_height=0.0):
    """Build a geometry-only pipeline configuration for a benchmark run."""
    import yaml

    root = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((root / "config/datasets/habitat.yaml").read_text())
    config.update(
        default_verbosity=0,
        default_num_threads=8,
        log_path=str(output),
        enable_pgmo_logging=False,
    )
    config["active_window"].update(
        type="ReconstructionModule", full_update_separation_s=0
    )
    config["active_window"]["volumetric_map"]["with_semantics"] = False
    config["active_window"]["tsdf"]["semantic_integrator"] = {"type": ""}
    config["frontend"].update(type="GraphBuilder", enable_mesh_objects=False)
    config["frontend"]["keyframe_selector"] = dict(
        type="KeyframeSelector",
        feature_selector={"type": ""},
        keyframe_policy=dict(
            type="DistancePolicy", min_pose_separation=0.5, min_time_separation_s=0.2
        ),
        log_keyframes=True,
        block_on_full_queue=True,
        save_fields=["depth"],
        max_queue_size=0,
    )
    config["backend"].update(
        type="BackendModule",
        optimize_on_lc=False,
        enable_node_merging=False,
        save_graph_mode="JSON",
        save_mesh_mode="NONE",
    )
    config["backend"]["update_functors"] = {
        "agents": {"type": "UpdateAgentsFunctor"},
        "places": {"type": "UpdatePlacesFunctor"},
    }
    if place_source == "traversability":
        profile = yaml.safe_load(
            (
                root.parent / "hydra_ros/config/datasets/uhumans2_open_regions.yaml"
            ).read_text()
        )
        places = profile["frontend"]["traversability_places"]
        places.pop("sinks", None)
        # The HOV-SG poses describe the camera; the ROS profile describes the body.
        # Shift the queried vertical slab while preserving all RGB-D world poses.
        places["estimator"]["height_below"] += camera_height
        places["estimator"]["height_above"] -= camera_height
        config["frontend"]["freespace_places"] = {"type": ""}
        config["frontend"]["traversability_places"] = places
        config["backend"]["enable_node_merging"] = True
        config["backend"]["add_places_to_deformation_graph"] = False
        config["backend"]["update_functors"]["places"] = profile["backend"][
            "update_functors"
        ]["places"]

    return config


def reconstruct(args, scene):
    """Reconstruct a scene and publish its graph and keyframe manifest."""
    import shutil
    import uuid

    import hydra_python as hydra
    import yaml

    folder = scene_paths(args, scene)
    observations = json.loads((folder / "observations.json").read_text())
    width, height = observations["width"], observations["height"]
    # Each reconstruction owns its outputs and keyframe archives.
    run = folder / "hydra" / uuid.uuid4().hex
    config = hydra_config(run, args.place_source, args.camera_height)
    keyframes = run / "frontend/keyframes"
    (folder / "hydra_config.yaml").write_text(yaml.safe_dump(config))
    camera = hydra.make_camera(
        width=width,
        height=height,
        fx=width / 2,
        fy=width / 2,
        cx=width / 2,
        cy=height / 2,
        min_range=0.1,
        max_range=5.0,
    )
    hydra.set_log_level("error")
    hydra.init_config_context(["hydra", "--config-utilities-yaml", json.dumps(config)])
    context = hydra.RunContext()
    pipeline = hydra.HydraPipeline(camera, context, show_config=False)
    poses, _ = read_poses(args, scene)
    limit = min(
        observations["frame_count"], args.max_frames or observations["frame_count"]
    )
    start = time.monotonic()
    frames = 0
    try:
        for index in range(0, limit, args.stride):
            paths = frame_paths(folder, scene, index)
            depth = np.asarray(Image.open(paths["depth"])).astype(np.float32) * 0.001
            color = np.asarray(Image.open(paths["rgb"]).convert("RGB"))
            world_T_camera = optical_pose(poses[index])
            timestamp = (index + 1) * 100_000_000
            if not pipeline.step(
                timestamp,
                world_T_camera,
                color,
                depth,
                np.zeros(depth.shape, dtype=np.int32),
            ):
                raise RuntimeError(f"Hydra failed at {scene} frame {index}")

            frames += 1
            if frames % 25 == 0:
                print(
                    f"{scene}: reconstructed {frames} frames ({time.monotonic() - start:.1f}s)",
                    flush=True,
                )

    finally:
        pipeline.stop()

    pipeline.save()
    shutil.copyfile(run / "backend/dsg.json", folder / "hydra_graph.json")
    metadata = dict(
        input_frames=frames,
        stride=args.stride,
        elapsed_s=time.monotonic() - start,
        config_sha256=digest(folder / "hydra_config.yaml"),
        source_layer="PLACES",
        place_source=args.place_source,
        camera_height_m=args.camera_height,
        keyframe_directory=str(keyframes.relative_to(folder)),
        graph_sha256=digest(folder / "hydra_graph.json"),
    )
    (folder / "reconstruction.json").write_text(json.dumps(metadata, indent=2) + "\n")


def keyframe_indices(folder):
    """Read only the archives belonging to the published reconstruction."""
    metadata = json.loads((folder / "reconstruction.json").read_text())
    directory = folder / metadata.get("keyframe_directory", "keyframes")
    stamps = sorted(int(path.stem) for path in directory.glob("*.zip"))
    indices = np.array([stamp // 100_000_000 - 1 for stamp in stamps], dtype=np.int64)
    last_frame = (metadata["input_frames"] - 1) * metadata["stride"]
    if not len(indices) or np.any(indices < 0) or np.any(indices > last_frame):
        raise ValueError("Keyframes do not belong to the published reconstruction")

    return indices


def encode(args, scene):
    import sys

    sys.path.insert(0, str(args.hovsg.parent / "perception_models"))
    import torch
    from core.vision_encoder import pe, transforms

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is required for benchmark embedding generation")

    folder = scene_paths(args, scene)
    indices = keyframe_indices(folder)

    names = vocabulary(args)
    if not hasattr(args, "encoder"):
        args.encoder = (
            pe.CLIP.from_config("PE-Core-L14-336", pretrained=True).eval().cuda()
        )

    model = args.encoder
    preprocess = transforms.get_image_transform(model.image_size)
    tokenizer = transforms.get_text_tokenizer(model.context_length)
    features = []
    start = time.monotonic()
    with torch.inference_mode():
        queries = (
            model.encode_text(
                tokenizer([f"a photo of a {name}" for name in names]).cuda(),
                normalize=True,
            )
            .float()
            .cpu()
            .numpy()
        )
        for offset in range(0, len(indices), args.batch_size):
            batch = torch.stack(
                [
                    preprocess(
                        Image.open(frame_paths(folder, scene, int(index))["rgb"])
                    )
                    for index in indices[offset : offset + args.batch_size]
                ]
            ).cuda()
            features.append(
                model.encode_image(batch, normalize=True).float().cpu().numpy()
            )
            if offset % (args.batch_size * 10) == 0:
                print(
                    f"{scene}: embedded {min(offset + args.batch_size, len(indices))}/{len(indices)} keyframes",
                    flush=True,
                )

    np.savez_compressed(
        folder / "embeddings.npz",
        indices=indices,
        features=np.concatenate(features),
        queries=queries,
        names=np.array(names),
    )
    metadata = dict(
        encoder="PE-Core-L14-336",
        device=torch.cuda.get_device_name(),
        reconstruction_sha256=digest(folder / "reconstruction.json"),
        precision="float32",
        image_transform="squash-bilinear-336",
        keyframes=len(indices),
        prompt_template="a photo of a {label}",
        elapsed_s=time.monotonic() - start,
    )
    (folder / "encoding.json").write_text(json.dumps(metadata, indent=2) + "\n")


def visibility_tolerance(args):
    return 0.5 if getattr(args, "place_source", "gvd") == "traversability" else 0.1


def place_footprint(attrs):
    """Sample native place extents on the common global 5 cm evaluation grid."""
    center = np.asarray(attrs["position"])[:2]
    traversability = attrs["type"] == "TravNodeAttributes"
    radius = float(attrs["max_radius"] if traversability else attrs["distance"])
    lower = np.floor((center - radius) / 0.05).astype(int)
    upper = np.ceil((center + radius) / 0.05).astype(int)
    grid = np.stack(
        np.meshgrid(
            np.arange(lower[0], upper[0] + 1),
            np.arange(lower[1], upper[1] + 1),
            indexing="ij",
        ),
        axis=-1,
    ).reshape(-1, 2)
    xy = (grid + 0.5) * 0.05
    local = xy - center
    distance = np.linalg.norm(local, axis=1)
    if not traversability:
        return xy[distance <= max(radius, 0.05)]

    # Match TravNodeAttributes::contains at the place's own height: radii are
    # interpolated in angle, rather than connected as straight polygon edges.
    radii = np.asarray(attrs["radii"])
    if not len(radii) or not np.isfinite(radii).all() or np.any(radii < 0):
        raise ValueError("Traversability boundary must have finite nonnegative radii")

    bins = np.mod(np.arctan2(local[:, 1], local[:, 0]) / (2 * np.pi), 1) * len(radii)
    left = np.floor(bins).astype(int)
    limit = radii[left] + (radii[(left + 1) % len(radii)] - radii[left]) * (bins - left)
    inside = (distance < attrs["min_radius"]) | (
        (distance <= radius) & (distance <= limit)
    )
    return xy[inside]


def export(args, scene):
    from scipy.spatial import cKDTree

    folder = scene_paths(args, scene)
    observations = json.loads((folder / "observations.json").read_text())
    reconstruction = json.loads((folder / "reconstruction.json").read_text())
    expected = (
        observations["frame_count"] + reconstruction["stride"] - 1
    ) // reconstruction["stride"]
    if (
        observations["frame_count"] != observations["total_trajectory_frames"]
        or reconstruction["input_frames"] != expected
    ):
        raise ValueError(
            "Partial runs are pilots; rerun the full trajectory before export"
        )

    graph_path = folder / "hydra_graph.json"
    graph = json.loads(graph_path.read_text())
    places = sorted(
        (
            node
            for node in graph["nodes"]
            if node["attributes"]["type"]
            == (
                "TravNodeAttributes"
                if args.place_source == "traversability"
                else "PlaceNodeAttributes"
            )
        ),
        key=lambda node: node["id"],
    )
    if not places:
        raise ValueError(f"Hydra generated no PLACES in {scene}")

    ids = [node["id"] for node in places]
    positions = np.array([node["attributes"]["position"] for node in places])
    cached = np.load(folder / "embeddings.npz")
    if not np.array_equal(cached["indices"], keyframe_indices(folder)):
        raise ValueError(
            "Descriptor keyframes differ from the published reconstruction; re-encode"
        )

    features = assign_features_native(folder, scene, ids, positions, cached, args)
    embeddings = features["embeddings"]
    kappa = np.array(features["kappas"])
    rbar = np.array([entry["r_bar"] for entry in features["statistics"]])
    counts = np.array([entry["count"] for entry in features["statistics"]])
    valid = np.array([bool(feature) for feature in embeddings])
    gt = json.loads((folder / "ground_truth.json").read_text())
    bounds = np.array(gt["floor_bounds"])
    floors = np.clip(
        np.searchsorted(bounds, positions[:, 2], side="right") - 1, 0, len(bounds) - 2
    )
    geometry = []
    trees = [
        (room, cKDTree(np.asarray(room["points"])[:, [0, 2]])) for room in gt["rooms"]
    ]
    for index, node in enumerate(places):
        center = positions[index, :2]
        xy = place_footprint(node["attributes"])
        candidates = [
            (float(tree.query(center)[0]), room["id"])
            for room, tree in trees
            if room["floor"] == int(floors[index])
        ]
        closest = min(candidates) if candidates else (float("inf"), None)
        room = closest[1] if closest[0] <= 0.1 else None
        points = np.column_stack((xy[:, 0], np.zeros(len(xy)), xy[:, 1]))
        geometry.append(
            dict(floor=int(floors[index]), room=room, points=points.tolist())
        )

    selected = set(ids)
    edges = [
        [edge["source"], edge["target"]]
        for edge in graph["edges"]
        if edge["source"] in selected and edge["target"] in selected
    ]
    result = dict(
        ids=ids,
        positions=positions.tolist(),
        embeddings=embeddings,
        kappas=kappa.tolist(),
        statistics=[dict(r_bar=float(r), count=int(n)) for r, n in zip(rbar, counts)],
        queries=cached["queries"].tolist(),
        names=cached["names"].tolist(),
        edges=edges,
        geometry=geometry,
        rooms=gt["rooms"],
        metadata=dict(
            scene=scene,
            hydra_graph_sha256=digest(graph_path),
            embeddings_sha256=digest(folder / "embeddings.npz"),
            observations=json.loads((folder / "observations.json").read_text()),
            reconstruction=json.loads((folder / "reconstruction.json").read_text()),
            encoding=json.loads((folder / "encoding.json").read_text()),
            feature_assignment="Hydra FeatureView and computeVmfStats",
            habitat_to_hydra=HABITAT_TO_HYDRA.tolist(),
            floor_bounds=gt["floor_bounds"],
            place_source=args.place_source,
            geometry_mode=(
                "projected_traversability_radial_boundaries"
                if args.place_source == "traversability"
                else "projected_gvd_clearance_disks"
            ),
            ground_truth_projection=gt["projection"],
            feature_visibility_tolerance_m=visibility_tolerance(args),
        ),
    )
    args.inputs.mkdir(parents=True, exist_ok=True)
    destination = args.inputs / f"{scene}.json"
    pending = destination.with_suffix(".json.tmp")
    pending.write_text(json.dumps(result) + "\n")
    pending.replace(destination)
    print(
        f"{scene}: exported {len(ids)} places, {len(edges)} edges, {valid.sum()} with features",
        flush=True,
    )


def assign_features_native(folder, scene, ids, positions, cached, args):
    import subprocess

    observations = json.loads((folder / "observations.json").read_text())
    width, height = observations["width"], observations["height"]
    views = []
    for index, feature in zip(cached["indices"], cached["features"]):
        paths = frame_paths(folder, scene, int(index))
        pose = np.loadtxt(paths["pose"]).reshape(4, 4)
        views.append(
            dict(
                depth=str(paths["depth"]),
                feature=feature.tolist(),
                world_T_camera=optical_pose(pose).tolist(),
            )
        )

    camera = dict(
        width=width,
        height=height,
        fx=width / 2,
        fy=width / 2,
        cx=width / 2,
        cy=height / 2,
    )
    source = folder / "feature_views.json"
    source.write_text(
        json.dumps(
            dict(
                camera=camera,
                views=views,
                max_range_difference_m=visibility_tolerance(args),
            )
        )
    )
    points = folder / "feature_positions.json"
    points.write_text(json.dumps(dict(ids=ids, positions=positions.tolist())))
    output = folder / "native_features.json"
    executable = args.executable
    command = [
        str(executable),
        str(points),
        str(output),
        "--assign-features",
        str(source),
    ]
    subprocess.run(command, check=True)
    result = json.loads(output.read_text())
    if result["ids"] != ids:
        raise ValueError(
            "Native feature output does not match the frozen graph node order"
        )

    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "stage", choices=["render", "reconstruct", "encode", "ground_truth", "export"]
    )
    parser.add_argument("config", type=Path)
    parser.add_argument("--scene", choices=SCENES, action="append")
    parser.add_argument(
        "--max-frames", type=int, help="Pilot only; not valid for evaluation"
    )
    args = parser.parse_args()
    if args.max_frames is not None and args.max_frames < 1:
        parser.error("--max-frames must be positive")

    settings = load_config(args.config)
    for key in ("dataset", "hovsg", "output", "observations", "executable"):
        setattr(args, key, Path(settings[key]).resolve())

    args.inputs = args.output / "inputs"
    args.output = (
        args.observations if args.stage == "render" else args.output / "scenes"
    )
    args.place_source = settings["places"]
    args.camera_height = settings["camera_height_m"]
    args.stride = settings["frame_stride"]
    args.width, args.height, args.batch_size = 1080, 720, 8
    stages = {
        "render": render,
        "reconstruct": reconstruct,
        "encode": encode,
        "ground_truth": ground_truth,
        "export": export,
    }
    for scene in args.scene or SCENES:
        if args.stage != "render":
            source = args.observations / scene
            if not (source / "observations.json").is_file():
                raise FileNotFoundError(f"Render observations first: {source}")

            folder = scene_paths(args, scene)
            for name in ("rgb", "depth", "pose", "semantic", "observations.json"):
                target = folder / name
                expected = source / name
                if target.exists() or target.is_symlink():
                    if target.resolve() != expected.resolve():
                        raise ValueError(
                            "Observations changed; choose a new output directory"
                        )

                    continue

                target.symlink_to(expected)

        stages[args.stage](args, scene)


if __name__ == "__main__":
    main()
