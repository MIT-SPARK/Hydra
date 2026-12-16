"""Inventory local recording heights without decoding RGB-D frames."""

import concurrent.futures
import io
import json
import struct
from pathlib import Path
from zipfile import ZipFile

import numpy as np

ROOT = Path("/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214")


def _heights(poses):
    xyz = np.asarray(poses)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if not len(xyz):
        return {}

    return {
        "samples": len(xyz),
        "xyz_min": xyz.min(axis=0).tolist(),
        "xyz_max": xyz.max(axis=0).tolist(),
        "z_span_90_m": float(np.diff(np.quantile(xyz[:, 2], [0.05, 0.95]))[0]),
        "z_quantiles": np.quantile(
            xyz[:, 2], [0, 0.05, 0.25, 0.5, 0.75, 0.95, 1]
        ).tolist(),
    }


def _scannet(path):
    def read(stream, fmt):
        return struct.unpack("<" + fmt, stream.read(struct.calcsize("<" + fmt)))[0]

    with path.open("rb") as stream:
        read(stream, "I")
        stream.seek(read(stream, "Q"), 1)
        stream.seek(256 + 8 + 16 + 4, 1)
        count = read(stream, "Q")
        poses = []
        for index in range(count):
            pose = np.frombuffer(stream.read(64), "<f4").reshape(4, 4)
            stream.seek(16, 1)
            color = read(stream, "Q")
            depth = read(stream, "Q")
            stream.seek(color + depth, 1)
            if index % 30 == 0:
                poses.append(pose[:3, 3])

    return {
        "dataset": "scannet",
        "scene": path.parent.name,
        "frames": count,
        **_heights(poses),
    }


def _three_rscan(path):
    with ZipFile(path) as archive:
        names = sorted(n for n in archive.namelist() if n.endswith(".pose.txt"))
        poses = [
            np.loadtxt(io.BytesIO(archive.read(names[i])))[:3, 3]
            for i in np.linspace(0, len(names) - 1, min(80, len(names)), dtype=int)
        ]

    return {
        "dataset": "3rscan",
        "scene": path.parent.name,
        "frames": len(names),
        **_heights(poses),
    }


def _inspect(item):
    kind, path = item
    try:
        return _scannet(path) if kind == "scannet" else _three_rscan(path)
    except Exception as error:
        return {"dataset": kind, "scene": path.parent.name, "error": str(error)}


def main():
    """Save scan extents and report candidates with substantial vertical travel."""
    inputs = [
        ("scannet", p)
        for p in sorted(Path("/mnt/mirrors/ScanNet/scans").glob("scene*_00/*.sens"))
    ]
    inputs.extend(
        ("3rscan", p)
        for p in sorted(Path("/mnt/mirrors/3RSCAN").glob("*/sequence.zip"))
    )
    records = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        for index, record in enumerate(pool.map(_inspect, inputs)):
            records.append(record)
            if index % 100 == 0:
                print(index, "/", len(inputs), flush=True)

    (ROOT / "recording_inventory.json").write_text(json.dumps(records, indent=2) + "\n")
    for kind in ("scannet", "3rscan"):
        good = sorted(
            (r for r in records if r["dataset"] == kind and "z_span_90_m" in r),
            key=lambda r: r["z_span_90_m"],
            reverse=True,
        )
        print(kind, "count", len(good), "top", json.dumps(good[:12]), flush=True)


if __name__ == "__main__":
    main()
