"""Separate inclined stair surfaces from flat floors inside stair-area boxes."""

import json
import sys
from pathlib import Path

import habitat_sim
import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
OLD = ROOT.parent / "graph-followup-20261215"
sys.path.insert(0, str(PILOT))

from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import assign_places, sample_mesh
from hydra_python.evaluation.mp3d import graph_places


def _reference(scene):
    path = ROOT / (scene + ".inclined_navmesh.npz")
    if path.exists():
        return np.load(path)["points"]

    nav = habitat_sim.PathFinder()
    assert nav.load_nav_mesh(str(PILOT / (scene + ".navmesh")))
    vertices = np.asarray(nav.build_navmesh_vertices()) @ WORLD_T_HABITAT[:3, :3].T
    faces = np.asarray(nav.build_navmesh_vertex_indices()).reshape(-1, 3)
    triangles = vertices[faces]
    normals = np.cross(
        triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    )
    slopes = np.divide(
        np.linalg.norm(normals[:, :2], axis=1),
        np.abs(normals[:, 2]),
        out=np.full(len(normals), np.inf),
        where=np.abs(normals[:, 2]) > 1e-12,
    )
    selected = faces[(slopes > 0.1) & np.isfinite(slopes)]
    points = sample_mesh(vertices, selected, count=30000, seed=42)
    np.savez_compressed(path, points=points)
    return points


def main():
    """Score fixed inclined-surface references alongside legacy area definitions."""
    areas = {
        row["scene"]: row["stair_areas"]
        for row in json.loads((OLD / "stair_comparison.json").read_text())
    }
    rows = []
    for group in (OLD, ROOT):
        for line in (group / "tasks.jsonl").read_text().splitlines():
            task = json.loads(line)
            if group == OLD and not task["provenance"]["variant"].endswith(
                "stairs-v0.05"
            ):
                continue

            directory = group / "results" / task["task_id"]
            if not (directory / "study_metrics.json").exists():
                continue

            output = ROOT / "analysis" / (task["task_id"] + ".inclined.json")
            if output.exists():
                row = json.loads(output.read_text())
            else:
                scene = task["scene"]["scene_id"]
                points = _reference(scene)
                graph = load_result(directory)
                assigned = assign_places(
                    points, graph_places(graph), height_tolerance=0.2
                )
                observed = (
                    cKDTree(np.load(directory / "observed_surfaces.npy")).query(points)[
                        0
                    ]
                    <= 0.2
                )
                local = []
                scene_areas = areas.get(scene)
                if scene_areas is None:
                    poses = np.array(task["scene"]["options"]["resolved_trajectory"])
                    positions = poses[:, :3, 3] @ WORLD_T_HABITAT[:3, :3].T
                    changing = np.r_[False, np.abs(np.diff(positions[:, 2])) > 0.03]
                    distance = cKDTree(positions[changing, :2]).query(points[:, :2])[0]
                    masks = [distance <= 1.5]
                else:
                    masks = [
                        np.linalg.norm(points[:, :2] - area["center_xy"], axis=1)
                        <= area["radius_m"]
                        for area in scene_areas
                    ]

                for mask in masks:
                    seen = mask & observed
                    local.append(
                        {
                            "samples": int(mask.sum()),
                            "observed_samples": int(seen.sum()),
                            "coverage": float((assigned[mask] != 0).mean())
                            if mask.any()
                            else None,
                            "observed_coverage": float((assigned[seen] != 0).mean())
                            if seen.any()
                            else None,
                        }
                    )

                row = {
                    "scene": scene,
                    "variant": task["provenance"]["variant"],
                    "task_id": task["task_id"],
                    "definition": "Uniform area samples of navigable triangles with rise/run >0.1, scoped to frozen trajectory-derived stair areas; 20 cm height tolerance. Auxiliary geometry definition, not native semantic stair labels. Original metrics retained separately.",
                    "inclined_areas": local,
                }
                output.parent.mkdir(exist_ok=True)
                output.write_text(json.dumps(row, indent=2) + "\n")

            rows.append(row)
            print(row["scene"], row["variant"], row["inclined_areas"], flush=True)

    (ROOT / "inclined_analysis.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
