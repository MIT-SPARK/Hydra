"""Dataset annotations at the boundary of shared region evaluation."""

import json
from pathlib import Path

import numpy as np

from hydra_python.evaluation.region_geometry import Region, plane_grid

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


def _hm3d_reference(path):
    data = json.loads(path.read_text())
    levels = {
        int(level["id"]): (level["lower"], level["upper"])
        for level in data.get("levels", [])
    }
    rooms = []
    for room in data["regions"]:
        points = np.asarray(room["bev_region_points"], dtype=float).reshape(-1, 3)
        rooms.append(
            Region(
                int(room["id"]),
                room["category"],
                int(room["floor_id"]),
                points[:, [0, 2]] * [1, -1],
                room["min_height"],
                room["max_height"],
                levels.get(int(room["floor_id"])),
            )
        )

    return rooms


def _mp3d_reference(path, resolution):
    from shapely import contains_xy
    from spark_dsg.mp3d import get_rooms_from_mp3d_info, load_mp3d_info

    info = load_mp3d_info(path)
    rooms = []
    for room, entry in zip(get_rooms_from_mp3d_info(info, angle_deg=0), info["R"]):
        polygon = room.get_polygon_xy()
        points = plane_grid(polygon.bounds[:2], polygon.bounds[2:], resolution)
        inside = contains_xy(polygon, points[:, 0], points[:, 1])
        rooms.append(
            Region(
                entry["region_index"] + 1,
                ROOM_NAME_MAP.get(entry["label"]),
                entry["level_index"],
                points[inside],
                float(entry["bbox_min"][2]),
                float(entry["bbox_max"][2]),
            )
        )

    return rooms


def region_reference(task, config):
    """Load HOV-SG scene_info.json or MP3D house room annotations."""
    scene = task["scene"]
    if config.reference is not None:
        path = Path(config.reference.format(scene_id=scene["scene_id"]))
    elif scene["dataset"] == "mp3d":
        path = Path(scene["path"]) / f"{scene['scene_id']}.house"
    else:
        raise ValueError(
            "HM3D region evaluation requires regions.reference: scene_info.json"
        )

    if scene["dataset"] == "hm3d":
        rooms = _hm3d_reference(path)
    elif scene["dataset"] == "mp3d":
        rooms = _mp3d_reference(path, config.resolution_m)
    else:
        raise ValueError(f"Region annotations are unavailable for {scene['dataset']}")

    if not rooms or any(not len(room.points) for room in rooms):
        raise ValueError("Reference rooms must have nonempty projected geometry")

    if len({room.id for room in rooms}) != len(rooms):
        raise ValueError("Reference room IDs must be unique")

    return rooms, path.resolve()


def room_label_ids(names):
    """Map query names to a fixed taxonomy, retaining extra predicted categories."""
    vocabulary = list(dict.fromkeys(ROOM_NAME_MAP.values()))
    canonical = [ROOM_ALIASES.get(name, name) for name in names]
    vocabulary.extend(sorted(set(canonical) - set(vocabulary)))
    return {name: vocabulary.index(label) + 1 for name, label in zip(names, canonical)}
