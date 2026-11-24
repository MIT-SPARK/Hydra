"""The fixed HOV-SG HM3D cohort, rendering, and observed semantic ground truth."""

import hashlib
import json
import time

import numpy as np
from PIL import Image

HOV_REVISION = "d6e65a53c8be6faec3f01f00d1644d967f89e605"
HABITAT_TO_HYDRA = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)
OPTICAL_TO_OPENGL = np.diag([1.0, -1.0, -1.0])

SCENES = (
    "00824-Dd4bFSTQ8gi",
    "00829-QaLdnwvtxbs",
    "00843-DYehNKdT76V",
    "00861-GLAQ4DNUx5U",
    "00862-LT9Jq6dN3Ea",
    "00873-bxsVRursffK",
    "00877-4ok3usBNeis",
    "00890-6s7QHgap2fW",
)


def check_data(root):
    assets = [root / "hm3d_annotated_basis.scene_dataset_config.json"]
    for scene in SCENES:
        name = scene.split("-", 1)[1]
        assets.extend(
            root / "val" / scene / f"{name}.{suffix}"
            for suffix in ("basis.glb", "basis.navmesh", "semantic.glb", "semantic.txt")
        )

    return [str(path) for path in assets if not path.is_file()]


def digest(path):
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)

    return checksum.hexdigest()


def optical_pose(pose):
    world_T_camera = np.eye(4)
    world_T_camera[:3, :3] = HABITAT_TO_HYDRA @ pose[:3, :3] @ OPTICAL_TO_OPENGL
    world_T_camera[:3, 3] = HABITAT_TO_HYDRA @ pose[:3, 3]
    return world_T_camera


def read_poses(args, scene):
    path = args.hovsg / "hovsg/data/hm3dsem/metadata/poses" / f"{scene}.txt"
    return np.loadtxt(path).reshape(-1, 4, 4), path


def scene_paths(args, scene):
    folder = args.output / scene
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def frame_paths(folder, scene, index):
    name = f"{scene.split('-', 1)[1]}_{index:06}"
    return {
        key: folder / key / f"{name}.{suffix}"
        for key, suffix in (
            ("rgb", "png"),
            ("depth", "png"),
            ("semantic", "npy"),
            ("pose", "txt"),
        )
    }


def render(args, scene):
    import habitat_sim
    import magnum
    import quaternion

    missing = check_data(args.dataset)
    if missing:
        raise FileNotFoundError("Missing HM3D assets: " + ", ".join(missing))

    folder = scene_paths(args, scene)
    poses, pose_path = read_poses(args, scene)
    marker = folder / "observations.json"
    if marker.exists():
        previous = json.loads(marker.read_text())
        if (
            previous["poses_sha256"] != digest(pose_path)
            or previous["width"] != args.width
            or previous["height"] != args.height
        ):
            raise ValueError(
                "Poses or calibration changed; use a new observations directory"
            )

    name = scene.split("-", 1)[1]
    config = habitat_sim.SimulatorConfiguration()
    config.scene_id = str(args.dataset / "val" / scene / f"{name}.basis.glb")
    config.scene_dataset_config_file = str(
        args.dataset / "hm3d_annotated_basis.scene_dataset_config.json"
    )
    config.enable_physics = False
    # Use EGL selection; CUDA ordinal matching is unavailable in some headless builds.
    config.gpu_device_id = -1
    agent_config = habitat_sim.agent.AgentConfiguration()
    sensors = []
    for key, kind in (
        ("color_sensor", habitat_sim.SensorType.COLOR),
        ("depth_sensor", habitat_sim.SensorType.DEPTH),
        ("semantic", habitat_sim.SensorType.SEMANTIC),
    ):
        spec = habitat_sim.CameraSensorSpec()
        spec.uuid, spec.sensor_type = key, kind
        spec.resolution = [args.height, args.width]
        spec.position = magnum.Vector3(0.0, 0.0, 0.0)
        spec.sensor_subtype = habitat_sim.SensorSubType.PINHOLE
        spec.hfov = 90.0
        sensors.append(spec)

    agent_config.sensor_specifications = sensors
    for key in ("rgb", "depth", "semantic", "pose"):
        (folder / key).mkdir(exist_ok=True)

    start = time.monotonic()
    limit = min(len(poses), args.max_frames or len(poses))
    with habitat_sim.Simulator(
        habitat_sim.Configuration(config, [agent_config])
    ) as sim:
        import ctypes

        gl = ctypes.CDLL("libGL.so.1")
        gl.glGetString.restype = ctypes.c_char_p
        renderer = gl.glGetString(0x1F01).decode()
        if "NVIDIA" not in renderer:
            raise RuntimeError(f"Expected NVIDIA hardware rendering, got {renderer}")

        print(f"{scene}: renderer={renderer}, frames={limit}", flush=True)
        sim.seed(42)
        agent = sim.initialize_agent(0)
        for index, pose in enumerate(poses[:limit]):
            paths = frame_paths(folder, scene, index)
            if all(path.is_file() for path in paths.values()):
                continue

            state = habitat_sim.AgentState()
            state.position = pose[:3, 3]
            state.rotation = quaternion.from_rotation_matrix(pose[:3, :3])
            agent.set_state(state)
            obs = sim.get_sensor_observations()
            Image.fromarray(obs["color_sensor"][:, :, :3]).save(
                paths["rgb"], compress_level=1
            )
            # Match HOV-SG's uint16 millimeter depth conversion.
            Image.fromarray((obs["depth_sensor"] * 1000).astype(np.uint16)).save(
                paths["depth"], compress_level=1
            )
            np.save(paths["semantic"], obs["semantic"].astype(np.uint16))
            np.savetxt(paths["pose"], pose.reshape(1, 16), delimiter="\t")
            if index % 100 == 0:
                print(
                    f"{scene}: rendered {index + 1}/{limit} ({time.monotonic() - start:.1f}s)",
                    flush=True,
                )

    metadata = dict(
        scene=scene,
        poses_sha256=digest(pose_path),
        hovsg_revision=HOV_REVISION,
        width=args.width,
        height=args.height,
        hfov_degrees=90,
        frame_count=limit,
        total_trajectory_frames=len(poses),
        renderer=renderer,
        elapsed_s=time.monotonic() - start,
    )
    (folder / "observations.json").write_text(json.dumps(metadata, indent=2) + "\n")


def vocabulary(args):
    import csv

    path = args.hovsg / "hovsg/data/hm3dsem/metadata/Per_Scene_Region_Labels.csv"
    return sorted(
        {row["Region Category"].strip().lower() for row in csv.DictReader(path.open())}
    )


def region_labels(args, scene):
    import csv

    path = args.hovsg / "hovsg/data/hm3dsem/metadata/Per_Scene_Region_Labels.csv"
    return {
        int(row["Region #"]): row["Region Category"].strip().lower()
        for row in csv.DictReader(path.open())
        if row["Scene Name"] == scene
    }


def floor_bounds(args, scene):
    import ast
    import csv

    path = args.hovsg / "hovsg/data/hm3dsem/metadata/Per_Scene_Floor_Sep.csv"
    row = next(row for row in csv.DictReader(path.open()) if row["Scene Name"] == scene)
    return np.array(ast.literal_eval(row["Separation Heights"]))


def ground_truth(args, scene):
    import csv

    folder = scene_paths(args, scene)
    observations = json.loads((folder / "observations.json").read_text())
    if observations["frame_count"] != observations["total_trajectory_frames"]:
        raise ValueError(
            "Full HOV-SG trajectory observations are required for ground truth"
        )

    poses, _ = read_poses(args, scene)
    labels = region_labels(args, scene)
    names = vocabulary(args)
    annotation = args.dataset / "val" / scene / f"{scene.split('-', 1)[1]}.semantic.txt"
    with annotation.open() as stream:
        next(stream)
        objects = {int(row[0]): int(row[3]) for row in csv.reader(stream)}

    # A dense integer lookup decodes whole semantic images; -1 marks unannotated IDs.
    lookup = np.full(max(objects) + 1, -1, dtype=np.int32)
    for key, region in objects.items():
        if region in labels:
            lookup[key] = region

    height, width = observations["height"], observations["width"]
    v, u = np.indices((height, width), dtype=np.float32)
    # Native Habitat cameras face -Z and use +Y up.
    directions = np.stack(
        (
            (u - width / 2) / (width / 2),
            -(v - height / 2) / (width / 2),
            -np.ones_like(u),
        ),
        axis=-1,
    )
    cells = set()
    counts = np.zeros(max(labels) + 1, dtype=np.int64)
    heights = np.zeros_like(counts, dtype=float)
    start = time.monotonic()
    for index, pose in enumerate(poses):
        paths = frame_paths(folder, scene, index)
        depth = np.asarray(Image.open(paths["depth"])).astype(np.float32) * 0.001
        semantic = np.load(paths["semantic"])
        region = lookup[np.minimum(semantic, len(lookup) - 1)]
        valid = (depth > 0) & (semantic < len(lookup)) & (region >= 0)
        points = (directions[valid] * depth[valid, None]) @ pose[:3, :3].T + pose[:3, 3]
        region = region[valid]
        grid = np.floor(points[:, [0, 2]] * np.array([1, -1]) / 0.05).astype(np.int64)
        # Pack region and signed 5 cm floor-plane cell into a uint64 key.
        shifted = grid + (1 << 19)
        if np.any(shifted < 0) or np.any(shifted >= (1 << 20)):
            raise ValueError("Scene exceeds the supported 26 km grid bounds")

        keys = (
            (region.astype(np.uint64) << 40)
            | (shifted[:, 0].astype(np.uint64) << 20)
            | shifted[:, 1].astype(np.uint64)
        )
        cells.update(np.unique(keys).tolist())
        counts += np.bincount(region, minlength=len(counts))
        heights += np.bincount(region, weights=points[:, 1], minlength=len(counts))
        if index % 200 == 0:
            print(
                f"{scene}: GT projection {index + 1}/{len(poses)} ({time.monotonic() - start:.1f}s)",
                flush=True,
            )

    bounds = floor_bounds(args, scene)
    keys = np.array(sorted(cells), dtype=np.uint64)
    regions = keys >> 40
    rooms = []
    for region in sorted(labels):
        if not counts[region]:
            continue

        selected = keys[regions == region]
        x = ((selected >> 20) & ((1 << 20) - 1)).astype(np.int64) - (1 << 19)
        y = (selected & ((1 << 20) - 1)).astype(np.int64) - (1 << 19)
        points = np.column_stack(((x + 0.5) * 0.05, np.zeros(len(x)), (y + 0.5) * 0.05))
        floor = int(
            np.clip(
                np.searchsorted(bounds, heights[region] / counts[region], side="right")
                - 1,
                0,
                len(bounds) - 2,
            )
        )
        rooms.append(
            dict(
                id=region,
                floor=floor,
                label=names.index(labels[region]),
                points=points.tolist(),
            )
        )

    result = dict(
        rooms=rooms,
        projection="observed semantic surfaces on global 5 cm grid",
        resolution_m=0.05,
        floor_bounds=bounds.tolist(),
        frames=len(poses),
        labels_sha256=digest(
            args.hovsg / "hovsg/data/hm3dsem/metadata/Per_Scene_Region_Labels.csv"
        ),
        elapsed_s=time.monotonic() - start,
    )
    (folder / "ground_truth.json").write_text(json.dumps(result) + "\n")
