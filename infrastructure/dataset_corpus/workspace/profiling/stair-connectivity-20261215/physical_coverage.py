"""Measure supported stair footprints against the original rendered geometry."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
OLD = ROOT.parent / "graph-followup-20261215"
sys.path.insert(0, str(PILOT))

from hydra_python.datasets.artifacts import load_result
from hydra_python.datasets.readers.habitat import WORLD_T_HABITAT
from hydra_python.evaluation.geometry import assign_places
from hydra_python.evaluation.mp3d import graph_places
from mesh_probe import _world_mesh
from mesh_support import _physical_hits
from slope_analysis import _reference


def area_masks(task, points):
    """Return the same frozen trajectory-derived stair areas for every variant."""
    areas = {
        row["scene"]: row["stair_areas"]
        for row in json.loads((OLD / "stair_comparison.json").read_text())
    }
    scene_areas = areas.get(task["scene"]["scene_id"])
    if scene_areas is not None:
        return [
            np.linalg.norm(points[:, :2] - area["center_xy"], axis=1)
            <= area["radius_m"]
            for area in scene_areas
        ]

    poses = np.array(task["scene"]["options"]["resolved_trajectory"])
    positions = poses[:, :3, 3] @ WORLD_T_HABITAT[:3, :3].T
    changing = np.r_[False, np.abs(np.diff(positions[:, 2])) > 0.03]
    assert changing.any()
    distance = cKDTree(positions[changing, :2]).query(points[:, :2])[0]
    return [distance <= 1.5]


def _coverage(mask, assigned, valid, seen):
    observed = mask & seen
    return {
        "samples": int(mask.sum()),
        "projection_fraction": float(valid[mask].mean()) if mask.any() else None,
        "observed_samples": int(observed.sum()),
        "observed_fraction": float(seen[mask].mean()) if mask.any() else None,
        "coverage": float(((assigned[mask] != 0) & valid[mask]).mean())
        if mask.any()
        else None,
        "observed_coverage": float((assigned[observed] != 0).mean())
        if observed.any()
        else None,
    }


def main():
    """Retain unmatched projections in full-population denominators."""
    references = {}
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

            output = ROOT / "analysis" / (task["task_id"] + ".physical_coverage.json")
            row = json.loads(output.read_text()) if output.exists() else {}
            if row.get("version") != 2:
                scene = task["scene"]["scene_id"]
                if scene not in references:
                    original = _reference(scene)
                    cache = ROOT / (scene + ".mesh_projected-v2.npz")
                    if cache.exists():
                        data = np.load(cache)
                        physical = data["points"]
                        valid = data["valid"]
                    else:
                        physical, valid = _physical_hits(
                            _world_mesh(task), original, 0.4
                        )
                        np.savez_compressed(cache, points=physical, valid=valid)

                    references[scene] = original, physical, valid

                original, physical, valid = references[scene]
                graph = load_result(directory)
                assigned = assign_places(
                    physical, graph_places(graph), height_tolerance=0.2
                )
                seen = (
                    cKDTree(np.load(directory / "observed_surfaces.npy")).query(
                        physical
                    )[0]
                    <= 0.2
                ) & valid
                masks = area_masks(task, original)
                areas = [_coverage(mask, assigned, valid, seen) for mask in masks]
                union = _coverage(np.logical_or.reduce(masks), assigned, valid, seen)
                row = {
                    "version": 2,
                    "scene": scene,
                    "variant": task["provenance"]["variant"],
                    "task_id": task["task_id"],
                    "definition": "Original inclined-navmesh samples are projected vertically onto upward-facing rendered scene-mesh faces within 40 cm. Every original sample remains in the full denominator; unmatched projections count uncovered. Coverage checks actual mesh heights against place footprints at 20 cm. Observed subsets use the saved floor/stair depth observations within 20 cm of projected points. Original navigation metrics remain separate.",
                    "areas": areas,
                    "union": union,
                }
                output.parent.mkdir(exist_ok=True)
                output.write_text(json.dumps(row, indent=2) + "\n")

            rows.append(row)
            print(row["scene"], row["variant"], row["areas"], flush=True)

    (ROOT / "physical_coverage.json").write_text(json.dumps(rows, indent=2) + "\n")


if __name__ == "__main__":
    main()
