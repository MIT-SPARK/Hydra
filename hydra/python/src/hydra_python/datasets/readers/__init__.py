"""Discover and open dataset scenes."""

from pathlib import Path

from ..types import SceneSpec
from .prepared import PreparedReader
from .scannet import ScanNetReader

READERS = {
    "prepared": PreparedReader,
    "scannet": ScanNetReader,
    "scannet200": ScanNetReader,
}


def open_scene(scene):
    return READERS[scene.dataset](scene)


def discover(dataset, root, *, options=None):
    root = Path(root).expanduser().resolve()
    pattern = {
        "prepared": "*/scene.json",
        "scannet": "*/*.sens",
        "scannet200": "*/*.sens",
    }[dataset]
    seen = set()
    for path in sorted(root.glob(pattern)):
        if path.parent.name in seen:
            continue

        seen.add(path.parent.name)
        yield SceneSpec(
            dataset, str(path.parent), path.parent.name, dict(options or {})
        )
