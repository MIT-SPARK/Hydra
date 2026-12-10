"""Evaluation tools for Hydra scene graphs."""

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from hydra_python.datasets.artifacts import load_result, write_json
from hydra_python.evaluation.geometry import (
    assign_places,
    connectivity_scores,
    footprint_samples,
    navmesh_support,
    sample_navmesh,
)
from hydra_python.evaluation.objects import object_scores
from hydra_python.evaluation.regions import region_scores
from hydra_python.evaluation.timing import processing_rates

ROOM_NAME_MAP = {
    "a": "bathroom",
    "b": "bedroom",
    "c": "closet",
    "d": "dining room",
    "e": "lobby",
    "f": "family room",
    "g": "garage",
    "h": "hallway",
    "i": "library",
    "j": "laundry room",
    "k": "kitchen",
    "l": "living room",
    "m": "conference room",
    "n": "lounge",
    "o": "office",
    "p": "porch",
    "r": "game room",
    "s": "stairwell",
    "t": "toilet",
    "u": "utility room",
    "v": "theater",
    "w": "gym",
    "x": "outdoor",
    "y": "balcony",
    "z": "other room",
    "B": "bar",
    "C": "classroom",
    "D": "dining booth",
    "S": "spa",
    "Z": "junk",
    "U": "unknown",
}

ROOM_ALIASES = {
    "entryway": "lobby",
    "meeting room": "conference room",
    "recreation room": "game room",
    "stairs": "stairwell",
    "television room": "theater",
    "outdoor area": "outdoor",
    "junk room": "junk",
}


@dataclass
class _RoomAssignments:
    """Aligned reference and predicted rooms for navigation-mesh samples."""

    reference: np.ndarray
    predicted: np.ndarray
    reference_labels: np.ndarray
    predicted_labels: np.ndarray
    floors: np.ndarray

    def scores(self, mask=None):
        if mask is None:
            mask = slice(None)

        return region_scores(
            self.reference[mask],
            self.predicted[mask],
            self.reference_labels[mask],
            self.predicted_labels[mask],
        )


def room_label_ids(names):
    """Map query names to a fixed taxonomy, retaining extra predicted categories."""
    vocabulary = list(dict.fromkeys(ROOM_NAME_MAP.values()))
    canonical = [ROOM_ALIASES.get(name, name) for name in names]
    vocabulary.extend(sorted(set(canonical) - set(vocabulary)))
    return {name: vocabulary.index(label) + 1 for name, label in zip(names, canonical)}


def graph_places(graph):
    """Read planar footprints and retain their world heights."""
    result = []
    for node in graph.get_layer("PLACES").nodes:
        attrs = node.attributes
        if not hasattr(attrs, "radii") or not len(attrs.radii):
            continue

        angles = np.arange(len(attrs.radii)) * 2 * np.pi / len(attrs.radii)
        directions = np.column_stack((np.cos(angles), np.sin(angles)))
        boundary = directions * np.asarray(attrs.radii)[:, None]
        result.append(
            {
                "id": node.id.value,
                "height": float(attrs.position[2]),
                "boundary": boundary + attrs.position[:2],
                "parent": node.get_parent(),
            }
        )

    return result


def room_reference(points, info):
    from shapely import contains_xy
    from spark_dsg.mp3d import get_rooms_from_mp3d_info

    rooms = get_rooms_from_mp3d_info(info, angle_deg=0)
    result = np.zeros(len(points), dtype=np.int64)
    best = np.full(len(points), np.inf)
    for room, region in zip(rooms, info["R"]):
        dz = np.abs(points[:, 2] - region["bbox_min"][2])
        inside = contains_xy(room.get_polygon_xy(), points[:, 0], points[:, 1])
        mask = (dz < 1.0) & (dz < best) & inside
        result[mask] = region["region_index"] + 1
        best[mask] = dz[mask]

    return result


def reference_objects(info, category_mapping, object_labels):
    categories = {row["category_index"]: row["mpcat40_name"] for row in info["C"]}
    result = []
    for obj in info["O"]:
        label = category_mapping.get(categories.get(obj["category_index"]), 0)
        if label not in object_labels:
            continue

        third_axis = np.cross(obj["a0"], obj["a1"])
        axes = np.column_stack((obj["a0"], obj["a1"], third_axis))
        extent = np.abs(axes) @ obj["r"]
        result.append(
            {
                "id": obj["object_index"] + 1,
                "label": label,
                "box": [obj["pos"] - extent, obj["pos"] + extent],
            }
        )

    return result


def floor_connections(
    graph, nav, points, floors, floor_known, observed, supported_edges
):
    from itertools import combinations

    from scipy.spatial import cKDTree

    from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT

    habitat_points = points @ WORLD_T_HABITAT[:3, :3]
    islands = np.array([nav.get_island(p.astype(np.float32)) for p in habitat_points])
    expected = set()
    expected_observed = set()
    for island in np.unique(islands):
        levels = np.unique(floors[(islands == island) & floor_known])
        expected.update(
            (int(island), int(first), int(second))
            for first, second in combinations(levels, 2)
        )
        observed_levels = np.unique(
            floors[(islands == island) & floor_known & observed]
        )
        expected_observed.update(
            (int(island), int(first), int(second))
            for first, second in combinations(observed_levels, 2)
        )

    tree = cKDTree(points)
    node_levels = {}
    for node in graph.get_layer("PLACES").nodes:
        distance, index = tree.query(node.attributes.position)
        if distance <= 0.3 and floor_known[index]:
            node_levels[node.id.value] = (int(islands[index]), int(floors[index]))
        else:
            node_levels[node.id.value] = None

    edges = [
        (edge.source, edge.target)
        for edge, valid in zip(graph.get_layer("PLACES").edges, supported_edges)
        if valid
    ]
    result = connectivity_scores(node_levels, edges, expected)
    observed_scores = connectivity_scores(node_levels, edges, expected_observed)
    for key in (
        "expected_floor_connections",
        "recovered_floor_connections",
        "floor_connection_recall",
    ):
        result["observed_" + key] = observed_scores[key]

    return result


def cross_floor_rooms(predicted, floors, floor_known):
    rooms = np.unique(predicted[(predicted != 0) & floor_known])
    crossing = 0
    for room in rooms:
        samples = floors[(predicted == room) & floor_known]
        _, counts = np.unique(samples, return_counts=True)
        minimum_support = max(5, 0.05 * len(samples))
        supported_floors = np.count_nonzero(counts >= minimum_support)
        if supported_floors > 1:
            crossing += 1

    return crossing / len(rooms) if len(rooms) else None


def _graph_edge_support(graph, vertices, faces):
    segments = []
    for edge in graph.get_layer("PLACES").edges:
        first = graph.get_node(edge.source).attributes.position
        second = graph.get_node(edge.target).attributes.position
        length = np.linalg.norm(second - first)
        count = max(2, int(np.ceil(length / 0.1)) + 1)
        segments.append(np.linspace(first, second, count))

    if not segments:
        return []

    support = navmesh_support(np.vstack(segments), vertices, faces)
    offsets = np.cumsum([len(segment) for segment in segments])[:-1]
    return [part.all() for part in np.split(support, offsets)]


def _place_coverage(assigned, observed):
    mapped = assigned != 0
    seen_mapped = mapped[observed]
    observed_coverage = float(seen_mapped.mean()) if seen_mapped.size else None
    return {
        "navmesh_coverage": float(mapped.mean()),
        "observed_fraction": float(observed.mean()),
        "observed_coverage": observed_coverage,
    }


def _floor_coverage(rooms, assigned, observed):
    known = rooms.reference != 0
    groups = {
        str(level): known & (rooms.floors == level)
        for level in np.unique(rooms.floors[known])
    }
    groups["unassigned"] = ~known
    by_floor = {}
    for level, mask in groups.items():
        if not mask.any():
            continue

        by_floor[level] = {
            **_place_coverage(assigned[mask], observed[mask]),
            "regions": rooms.scores(mask),
        }

    return by_floor


def _evaluator_fingerprint():
    identity = hashlib.sha256()
    for source in sorted(Path(__file__).parent.glob("*.py")):
        identity.update(source.name.encode())
        identity.update(source.read_bytes())

    return identity.hexdigest()


def _load_navmesh(scene_path, scene_id):
    import habitat_sim

    from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT

    nav = habitat_sim.PathFinder()
    if not nav.load_nav_mesh(str(scene_path / f"{scene_id}.navmesh")):
        raise ValueError("Cannot load scene navigation mesh")

    vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
    faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
    return nav, vertices, faces


def _observed_samples(directory, points):
    from scipy.spatial import cKDTree

    observed_points = np.load(directory / "observed_surfaces.npy")
    if not len(observed_points):
        return np.zeros(len(points), dtype=bool)

    distances, _ = cKDTree(observed_points).query(points)
    return distances <= 0.2


def _assign_rooms(graph, places, assigned, points, info, prompts):
    reference = room_reference(points, info)
    region_info = {r["region_index"] + 1: r for r in info["R"]}
    names = room_label_ids([*ROOM_NAME_MAP.values(), *prompts])
    reference_labels = np.zeros(len(reference), dtype=np.int64)
    floors = np.zeros(len(reference), dtype=np.int64)
    for index, room_id in enumerate(reference):
        if not room_id:
            continue

        room = region_info[int(room_id)]
        category = ROOM_NAME_MAP.get(room["label"])
        reference_labels[index] = names.get(category, 0)
        floors[index] = room["level_index"]

    parents = {place["id"]: place["parent"] for place in places}
    predicted = np.array([parents.get(int(i)) or 0 for i in assigned], dtype=np.int64)
    query_labels = [0, *(names[prompt] for prompt in prompts)]
    predicted_labels = np.zeros(len(predicted), dtype=np.int64)
    for index, room_id in enumerate(predicted):
        if not room_id:
            continue

        room = graph.get_node(int(room_id))
        predicted_labels[index] = query_labels[room.attributes.semantic_label]

    return _RoomAssignments(
        reference, predicted, reference_labels, predicted_labels, floors
    )


def _object_metrics(graph, targets, visibility):
    visible = [obj for obj in targets if visibility.get(str(obj["id"]), 0) >= 3]
    predictions = []
    for node in graph.get_layer("OBJECTS").nodes:
        corners = np.asarray(node.attributes.bounding_box.corners())
        predictions.append(
            {
                "label": node.attributes.semantic_label,
                "box": [corners.min(axis=0), corners.max(axis=0)],
            }
        )

    return {
        str(threshold): {
            "all": object_scores(predictions, targets, threshold),
            "visible": object_scores(predictions, visible, threshold),
        }
        for threshold in (0.25, 0.5)
    }


def evaluate_mp3d(directory, *, samples=30000):
    """Evaluate a saved MP3D result using its task and observation artifacts."""
    from spark_dsg.mp3d import load_mp3d_info

    directory = Path(directory)
    task = json.loads((directory / "task.json").read_text())
    scene = task["scene"]
    root = Path(scene["path"])
    nav, vertices, faces = _load_navmesh(root, scene["scene_id"])
    points = sample_navmesh(vertices, faces, samples)
    graph = load_result(directory)
    places = graph_places(graph)
    assigned = assign_places(points, places)
    observed = _observed_samples(directory, points)
    footprints = footprint_samples(places)
    supported = navmesh_support(footprints, vertices, faces)
    edge_support = _graph_edge_support(graph, vertices, faces)

    info = load_mp3d_info(root / f"{scene['scene_id']}.house")
    rooms = _assign_rooms(
        graph, places, assigned, points, info, task["embeddings"]["region_prompts"]
    )
    floor_known = rooms.reference != 0
    targets = reference_objects(
        info, scene["options"]["category_mapping"], task["labelspace"]["object_labels"]
    )
    visibility = json.loads((directory / "visible_objects.json").read_text())
    is_khronos = task["hydra"]["active_window"].get("type") == "ActiveWindow"
    unsupported_area = float(1 - supported.mean()) if supported.size else None
    unsupported_edges = float(1 - np.mean(edge_support)) if edge_support else None
    result = {
        "evaluator_sha256": _evaluator_fingerprint(),
        "rates": processing_rates(directory, exclude_final_update=is_khronos),
        "scene": scene["scene_id"],
        "semantics": task["semantics"]["type"],
        "place_count": len(places),
        "navmesh_area_m2": nav.navigable_area,
        **_place_coverage(assigned, observed),
        "unsupported_footprint_fraction": unsupported_area,
        "unsupported_edge_fraction": unsupported_edges,
        "floors": _floor_coverage(rooms, assigned, observed),
        "connectivity": floor_connections(
            graph, nav, points, rooms.floors, floor_known, observed, edge_support
        ),
        "cross_floor_room_fraction": cross_floor_rooms(
            rooms.predicted, rooms.floors, floor_known
        ),
        "regions": rooms.scores(),
        "regions_observed": rooms.scores(observed),
        "objects_aabb": _object_metrics(graph, targets, visibility),
    }
    write_json(directory / "metrics.json", result)
    np.savez_compressed(
        directory / "evaluation_samples.npz",
        points=points,
        places=assigned,
        observed=observed,
        reference_rooms=rooms.reference,
        predicted_rooms=rooms.predicted,
        floors=rooms.floors,
        floor_known=floor_known,
    )
    return result


def plot_mp3d_result(directory):
    """Save per-floor coverage diagnostics beside metrics."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.colors import ListedColormap
    from matplotlib.figure import Figure

    directory = Path(directory)
    data = np.load(directory / "evaluation_samples.npz")
    floors = np.unique(data["floors"][data["floor_known"]])
    groups = [
        (f"Floor {floor}", data["floor_known"] & (data["floors"] == floor))
        for floor in floors
    ]
    if (~data["floor_known"]).any():
        groups.append(("Unassigned ground truth", ~data["floor_known"]))

    colors = ListedColormap(["#d4d4d4", "#db604f", "#238b45"])
    figure = Figure(figsize=(5 * len(groups), 5))
    FigureCanvasAgg(figure)
    axes = figure.subplots(1, len(groups), squeeze=False)
    for axis, (name, mask) in zip(axes[0], groups):
        mapped = data["places"][mask] != 0
        observed = data["observed"][mask].astype(int)
        status = np.where(mapped, 2, observed)
        points = data["points"][mask]
        axis.scatter(
            points[:, 0], points[:, 1], c=status, cmap=colors, vmin=0, vmax=2, s=2
        )
        axis.set_title(f"{name}: green mapped, red observed gaps")
        axis.set_aspect("equal")

    figure.tight_layout()
    figure.savefig(directory / "coverage.png", dpi=160)
