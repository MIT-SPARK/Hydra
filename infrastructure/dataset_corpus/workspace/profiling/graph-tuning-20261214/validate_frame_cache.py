"""Compare sampled replay frames with the native ScanNet reader."""

import itertools
import json

import numpy as np
from adapters import CachedScanNet
from hydra_python.datasets.readers.scannet import ScanNetReader
from hydra_python.datasets.types import SceneSpec
from references import ROOT

for name in ["scene0069_00", "scene0000_00"]:
    task = next(
        json.loads(line)
        for line in (ROOT / "tasks.jsonl").read_text().splitlines()
        if json.loads(line)["scene"]["scene_id"] == name
    )
    scene = SceneSpec(**task["scene"])
    replay = CachedScanNet(scene)
    if not replay.index.exists():
        replay.close()
        print("Cache not complete", name, flush=True)
        continue

    native = ScanNetReader(scene)
    expected = (
        frame
        for index, frame in enumerate(native)
        if index % scene.options["stride"] == 0
    )
    count = 0
    for original, cached in itertools.islice(zip(expected, replay), 10):
        assert original.source_id == cached.source_id
        assert original.timestamp_ns == cached.timestamp_ns
        for field in ["world_T_body", "rgb", "depth", "labels", "instances"]:
            np.testing.assert_array_equal(
                getattr(original, field), getattr(cached, field)
            )

        count += 1

    assert count == 10
    native.close()
    replay.close()
    print(
        "EXACT_REPLAY",
        name,
        count,
        "sampled frames; poses, timestamps, and all images match",
        flush=True,
    )
