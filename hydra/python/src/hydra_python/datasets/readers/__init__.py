"""Discover and open dataset scenes."""

from pathlib import Path

from hydra_python.datasets.readers.arkitscenes import ARKitReader
from hydra_python.datasets.readers.prepared import PreparedReader
from hydra_python.datasets.readers.scannet import ScanNetReader
from hydra_python.datasets.readers.scannetpp import ScanNetPPReader
from hydra_python.datasets.readers.three_rscan import ThreeRScanReader
from hydra_python.datasets.types import SceneSpec

READERS = {
    "prepared": PreparedReader,
    "scannet": ScanNetReader,
    "scannet200": ScanNetReader,
    "3rscan": ThreeRScanReader,
    "arkitscenes": ARKitReader,
    "scannetpp": ScanNetPPReader,
}


def open_scene(scene):
    if scene.dataset in ("hm3d", "mp3d"):
        from hydra_python.datasets.readers.habitat import HabitatReader

        return HabitatReader(scene)

    return READERS[scene.dataset](scene)


def discover(dataset, root, *, options=None):
    root = Path(root).expanduser().resolve()
    options = options or {}
    patterns = {
        "prepared": "*/scene.json",
        "scannet": "*/*.sens",
        "scannet200": "*/*.sens",
        "3rscan": "*/sequence/_info.txt",
        "arkitscenes": "**/lowres_wide.traj",
        "scannetpp": "*/iphone/nerfstudio/transforms.json",
        "hm3d": "**/*.basis.glb",
        "mp3d": "**/*.glb",
    }
    seen = set()
    paths = set(root.glob(patterns[dataset]))
    if dataset == "3rscan":
        paths.update(root.glob("*/sequence.zip"))

    for path in sorted(paths):
        if dataset in ("hm3d", "mp3d"):
            if ".semantic." in path.name:
                continue

            scene_root = path.parent
            scene_id = path.parent.name
        else:
            scene_root = path.parent
            if dataset == "3rscan" and path.name == "_info.txt":
                scene_root = path.parent.parent
            elif dataset == "scannetpp":
                scene_root = path.parent.parent.parent

            scene_id = scene_root.name
            if dataset == "arkitscenes" and scene_id.endswith("_frames"):
                scene_id = scene_root.parent.name

        if scene_id in seen:
            continue

        seen.add(scene_id)
        yield SceneSpec(dataset, str(scene_root), scene_id, dict(options))
