"""Plot the specific stair path before and after clearance refinement."""

import json
import sys
from pathlib import Path

import habitat_sim
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT


def main():
    """Show navigation geometry, the recorded route and failed graph segments."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    selected = [tasks[index] for index in (17, 29)]
    nav = habitat_sim.PathFinder()
    assert nav.load_nav_mesh(
        str(
            ROOT.parent
            / "graph-tuning-20261214"
            / (selected[0]["scene"]["scene_id"] + ".navmesh")
        )
    )
    vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
    triangles = vertices[np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)]
    fig = plt.figure(figsize=(14, 7))
    for index, task in enumerate(selected):
        directory = ROOT / (task["task_id"] + ".path_probe")
        summary = json.loads(directory.with_suffix(".path_probe.json").read_text())
        data = np.load(directory.with_suffix(".path_probe.npz"))
        segments = data["segments"]
        route = data["route"]
        lower = route.min(axis=0) - [0.5, 0.5, 0.4]
        upper = route.max(axis=0) + [0.5, 0.5, 0.4]
        centers = triangles.mean(axis=1)
        local = ((centers >= lower) & (centers <= upper)).all(axis=1)
        ax = fig.add_subplot(1, 2, index + 1, projection="3d")
        ax.add_collection3d(
            Poly3DCollection(
                triangles[local], facecolor="0.7", alpha=0.22, edgecolor="none"
            )
        )
        ax.plot(
            *route.T,
            color="#2469a5",
            linewidth=1,
            alpha=0.8,
            label="input route (navigation height)",
        )
        failed = [np.array(row["endpoints"]) for row in summary["failed_segments"]]
        for segment in segments:
            invalid = any(np.allclose(segment, candidate) for candidate in failed)
            ax.plot(*segment.T, color="#c63636" if invalid else "#14883b", linewidth=2)

        ax.scatter(*data["anchors"].T, color="black", s=30)
        ax.set_xlim(lower[0], upper[0])
        ax.set_ylim(lower[1], upper[1])
        ax.set_zlim(lower[2], upper[2])
        ax.set_box_aspect(upper - lower)
        ax.view_init(elev=23, azim=-45)
        ax.set_xlabel("World X [m]")
        ax.set_ylabel("World Y [m]")
        ax.set_zlabel("Elevation [m]")
        ax.set_title(
            task["provenance"]["variant"]
            + f"\n{len(failed)} failed segments on shortest graph path",
            fontsize=11,
        )

    fig.suptitle(
        "VzqfbhrpDEA tuning path: green supported / red failed; gray navigation mesh",
        fontsize=12,
    )
    fig.subplots_adjust(left=0.01, right=0.95, bottom=0.05, top=0.86, wspace=0.02)
    fig.savefig(ROOT / "connection-paths.png", dpi=150)
    print("SAVED connection-paths.png")


if __name__ == "__main__":
    main()
