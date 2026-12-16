"""Inspect reference mesh labels and pilot floor heights."""

import json
from pathlib import Path

import numpy as np
import trimesh

root = Path("/mnt/mirrors/3RSCAN")
for name in [
    "5630cfd8-12bf-2860-8773-e3dde9da2aff",
    "422885c3-192d-25fc-844a-645180810bfd",
    "00d42bed-778d-2ac6-86a7-0e0e5f5f5660",
]:
    path = root / name
    mesh = trimesh.load(path / "labels.instances.annotated.v2.ply", process=False)
    print(name, mesh.vertices.shape, mesh.metadata.keys(), flush=True)
    print(str(mesh.metadata)[:600], flush=True)
    groups = json.loads((path / "semseg.v2.json").read_text())["segGroups"]
    segments = np.array(
        json.loads((path / "mesh.refined.0.010000.segs.v2.json").read_text())[
            "segIndices"
        ]
    )
    print("groups", [(g["id"], g["label"]) for g in groups], flush=True)
    for g in groups:
        if g["label"] != "floor":
            continue

        points = np.asarray(mesh.vertices)[np.isin(segments, g["segments"])]
        print(
            "floor",
            g["id"],
            len(points),
            np.quantile(points, [0, 0.05, 0.5, 0.95, 1], axis=0).tolist(),
            flush=True,
        )
