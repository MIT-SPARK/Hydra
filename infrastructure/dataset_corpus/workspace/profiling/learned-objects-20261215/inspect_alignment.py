"""Inspect the learned masks against independently projected mesh annotations."""

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))
from adapters import AnnotatedThreeRScan
from hydra_python.datasets.readers.three_rscan import ThreeRScanReader
from hydra_python.datasets.types import SceneSpec


def main():
    """Render color, depth, projected instances, and cached learned masks."""
    task = next(
        json.loads(line)
        for line in (ROOT / "tasks.jsonl").read_text().splitlines()
        if json.loads(line)["provenance"]["variant"] == "upright-confidence"
    )
    scene = SceneSpec(**task["scene"])
    annotated = AnnotatedThreeRScan(scene)
    native = ThreeRScanReader(scene)
    indices = {40, 120, 200, 280, 360, 420}
    captured = []
    for index, frame in enumerate(native):
        if index not in indices:
            continue

        rgb = frame.rgb[::2, ::2]
        depth = frame.depth[::2, ::2]
        points = (annotated.rays * depth[..., None]).reshape(
            -1, 3
        ) @ frame.world_T_body[:3, :3].T + frame.world_T_body[:3, 3]
        valid = np.isfinite(points).all(axis=1) & (depth.ravel() > 0)
        distances = np.full(len(points), np.inf)
        nearest = np.zeros(len(points), dtype=int)
        distances[valid], nearest[valid] = annotated.tree.query(
            points[valid], workers=2
        )
        labels = np.where(distances <= 0.075, annotated.labels[nearest], 0).reshape(
            depth.shape
        )
        import hashlib

        digest = hashlib.sha256(json.dumps(task["semantics"], sort_keys=True).encode())
        digest.update(frame.rgb.tobytes())
        digest.update(b"3")
        with np.load(ROOT / "cache" / (digest.hexdigest() + ".npz")) as saved:
            learned = saved["labels"]

        captured.append((index, rgb, depth, labels, learned))

    fig, axes = plt.subplots(len(captured), 4, figsize=(14, len(captured) * 4))
    for ax_row, (index, rgb, depth, labels, learned) in zip(axes, captured):
        for ax, data, title in zip(
            ax_row,
            (rgb, depth, labels, learned),
            (
                "RGB upright",
                "Registered depth",
                "Projected GT categories",
                "Learned categories",
            ),
        ):
            ax.imshow(
                np.rot90(data, 3),
                cmap="tab20" if data.ndim == 2 and data is not depth else None,
            )
            ax.set_title(f"{index}: {title}")
            ax.axis("off")

    fig.tight_layout()
    fig.savefig(ROOT / "alignment.png", dpi=130)
    plt.close(fig)
    native.close()
    annotated.close()


if __name__ == "__main__":
    main()
