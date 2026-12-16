"""Native mesh references and explicit category mappings for the pilot study."""

import csv
import json
from pathlib import Path

import numpy as np
import trimesh
from hydra_python.evaluation.geometry import sample_mesh
from hydra_python.evaluation.objects import Object

ROOT = Path("/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214")
ALIASES = {
    "couch": "sofa",
    "sofa chair": "chair",
    "armchair": "chair",
    "office chair": "chair",
    "dining chair": "chair",
    "desk chair": "chair",
    "pillow": "cushion",
    "bedside table": "table",
    "nightstand": "table",
    "night stand": "table",
    "coffee table": "table",
    "dining table": "table",
    "desk": "table",
    "tv": "tv_monitor",
    "television": "tv_monitor",
    "lamp": "lighting",
    "table lamp": "lighting",
    "ceiling lamp": "lighting",
    "light": "lighting",
    "bookshelf": "shelving",
    "shelf": "shelving",
    "shelves": "shelving",
    "dresser": "chest_of_drawers",
    "chest of drawers": "chest_of_drawers",
    "wardrobe": "cabinet",
    "kitchen cabinet": "cabinet",
    "kitchen counter": "counter",
    "stair": "stairs",
    "staircase": "stairs",
    "object": "objects",
    "plant pot": "plant",
    "potted plant": "plant",
    "shower curtain": "curtain",
    "refrigerator": "appliances",
    "oven": "appliances",
    "microwave": "appliances",
    "washing machine": "appliances",
    "dishwasher": "appliances",
}


def category_mapping(labelspace):
    """Map native category strings into the study's declared vocabulary."""
    mapping = {row["name"]: row["label"] for row in labelspace["label_names"]}
    mapping.update(
        {name.replace("_", " "): label for name, label in list(mapping.items())}
    )
    mapping.update(
        {name: mapping[target] for name, target in ALIASES.items() if target in mapping}
    )
    return mapping


def three_rscan_mesh(path, mapping):
    """Read mesh instances without merging rescan identities or reference frames."""
    mesh = trimesh.load(path / "labels.instances.annotated.v2.ply", process=False)
    segments = np.asarray(
        json.loads((path / "mesh.refined.0.010000.segs.v2.json").read_text())[
            "segIndices"
        ]
    )
    groups = json.loads((path / "semseg.v2.json").read_text())["segGroups"]
    vertices = np.asarray(mesh.vertices)
    if len(vertices) != len(segments):
        raise ValueError("3RScan instance segmentation does not match the mesh")

    labels = np.zeros(len(vertices), dtype=np.int32)
    instances = np.zeros(len(vertices), dtype=np.int32)
    objects = []
    for group in groups:
        mask = np.isin(segments, group["segments"])
        label = mapping.get(group["label"].split(" /")[0], 0)
        labels[mask] = label
        instances[mask] = int(group["id"])
        if mask.any():
            points = vertices[mask]
            objects.append(
                Object.from_box(
                    int(group["id"]), label, [points.min(axis=0), points.max(axis=0)]
                )
            )

    return mesh, labels, instances, objects


def _floor_samples(mesh, labels, floor_ids):
    faces = np.asarray(mesh.faces)
    floor = np.isin(labels, floor_ids)
    selected = floor[faces].all(axis=1)
    if not selected.any():
        return np.empty((0, 3))

    area = trimesh.triangles.area(np.asarray(mesh.vertices)[faces[selected]]).sum()
    points = sample_mesh(
        mesh.vertices, faces[selected], count=max(2000, int(area * 1600))
    )
    cells, indices = np.unique(
        np.floor(points / 0.05).astype(int), axis=0, return_index=True
    )
    return points[indices]


def build_three_rscan_reference(name, mapping):
    """Save independently annotated object boxes and floor geometry."""
    path = Path("/mnt/mirrors/3RSCAN") / name
    mesh, labels, instances, objects = three_rscan_mesh(path, mapping)
    floors = _floor_samples(mesh, labels, [mapping["floor"]])
    np.savez_compressed(ROOT / (name + ".geometry.npz"), floor_points=floors)
    info = {
        "objects": [
            {"id": o.id, "label": o.label, "box": o.box.tolist()} for o in objects
        ],
        "floor_z_quantiles": np.quantile(
            floors[:, 2], [0, 0.05, 0.5, 0.95, 1]
        ).tolist(),
        "source": str(path),
        "annotation_transfer_tolerance_m": 0.075,
    }
    (ROOT / (name + ".mesh_reference.json")).write_text(json.dumps(info, indent=2))
    return info


def build_hm3d_reference(name, mapping):
    """Build full floor geometry from native semantic mesh colors and room IDs."""
    path = Path("/mnt/mirrors/hm3d") / name
    annotations = {}
    with next(path.glob("*.semantic.txt")).open() as stream:
        next(stream)
        for row in csv.reader(stream):
            annotations[int(row[1], 16)] = (int(row[0]), row[2], int(row[3]))

    old = json.loads(
        (
            Path("profiling/region-evaluation-validation/hm3d")
            / name
            / "scene_info.json"
        ).read_text()
    )
    room_names = {room["id"]: room["category"] for room in old["regions"]}
    scene = trimesh.load(next(path.glob("*.semantic.glb")), process=False)
    room_points = {}
    boxes = {}
    for node in scene.graph.nodes_geometry:
        transform, geometry = scene.graph[node]
        mesh = scene.geometry[geometry].copy()
        colors = np.asarray(mesh.visual.to_color().vertex_colors)[:, :3].astype(
            np.int64
        )
        codes = colors @ np.array([65536, 256, 1])
        mesh.apply_transform(transform)
        for code in np.unique(codes):
            instance, category, room = annotations.get(int(code), (0, "", -1))
            if instance:
                vertices = np.asarray(mesh.vertices)[codes == code]
                bounds = np.array([vertices.min(axis=0), vertices.max(axis=0)])
                if instance in boxes:
                    bounds = np.array(
                        [
                            np.minimum(boxes[instance]["box"][0], bounds[0]),
                            np.maximum(boxes[instance]["box"][1], bounds[1]),
                        ]
                    )

                boxes[instance] = {
                    "id": instance + 1,
                    "label": mapping.get(category, 0),
                    "category": category,
                    "box": bounds.tolist(),
                }

            if category != "floor" or room < 0:
                continue

            samples = _floor_samples(mesh, (codes == code).astype(int), [1])
            if len(samples):
                room_points.setdefault(room, []).append(samples)

    medians = sorted(
        np.median(np.concatenate(points)[:, 2]) for points in room_points.values()
    )
    levels = []
    for height in medians:
        if not levels or height - levels[-1] > 1.2:
            levels.append(float(height))

    rooms = []
    floor_points = []
    for room, pieces in sorted(room_points.items()):
        points = np.concatenate(pieces)
        cells, indices = np.unique(
            np.floor(points / 0.05).astype(int), axis=0, return_index=True
        )
        points = points[indices]
        floor = int(np.argmin(np.abs(np.asarray(levels) - np.median(points[:, 2]))))
        rooms.append(
            {
                "id": room,
                "category": room_names.get(room),
                "floor_id": floor,
                "min_height": float(np.quantile(points[:, 2], 0.01) - 0.15),
                "max_height": float(np.quantile(points[:, 2], 0.99) + 2.0),
                "bev_region_points": points[:, [0, 2, 1]]
                .dot(np.diag([1, 1, -1]))
                .tolist(),
            }
        )
        floor_points.append(points)

    output = {
        "regions": rooms,
        "levels": [
            {"id": i, "lower": z - 0.25, "upper": z + 2.0} for i, z in enumerate(levels)
        ],
        "geometry_source": str(next(path.glob("*.semantic.glb"))),
        "category_source": "Existing room category metadata; geometry resampled from the full native annotated mesh",
        "sampling": "Seed 42, 1600 area samples/m2, deduplicated in 5 cm cells",
    }
    (ROOT / (name + ".mesh_reference.json")).write_text(
        json.dumps(
            {
                "objects": list(boxes.values()),
                "source": str(next(path.glob("*.semantic.glb"))),
            },
            indent=2,
        )
    )
    (ROOT / (name + ".scene_info.json")).write_text(json.dumps(output))
    np.savez_compressed(
        ROOT / (name + ".geometry.npz"), floor_points=np.concatenate(floor_points)
    )
    print(
        "HM3D full reference",
        name,
        "rooms",
        len(rooms),
        "floor heights",
        levels,
        flush=True,
    )
    return output
