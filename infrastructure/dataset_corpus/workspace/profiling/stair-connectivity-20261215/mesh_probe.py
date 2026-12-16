"""Check inclined navigation references against original rendered scene geometry."""

import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.geometry import assign_places
from hydra_python.evaluation.mp3d import graph_places


def _world_mesh(task):
    options = task["scene"]["options"]
    mesh = trimesh.load(
        options["mesh"], force="mesh", process=False, skip_materials=True
    )
    attributes = json.loads(Path(options["dataset_config"]).read_text())["stages"][
        "default_attributes"
    ]
    up = np.asarray(attributes.get("up", [0, 1, 0]), dtype=float)
    front = np.asarray(attributes.get("front", [0, 0, -1]), dtype=float)
    up /= np.linalg.norm(up)
    right = np.cross(front, up)
    right /= np.linalg.norm(right)
    front = np.cross(up, right)
    transform = np.eye(4)
    transform[:3, :3] = np.stack((right, front, up))
    transform[:3, 3] = -transform[:3, :3] @ attributes.get("origin", [0, 0, 0])
    mesh.apply_transform(transform)
    return mesh


def main():
    """Measure projection offsets and physical coverage without altering old metrics."""
    scene = sys.argv[1] if len(sys.argv) > 1 else "00843-DYehNKdT76V"
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    selected = [
        task
        for task in tasks
        if task["scene"]["scene_id"] == scene
        and task["provenance"]["variant"]
        in (
            "baseline-audit",
            "ordered-v0.05",
            "ordered-v0.1",
            "compact-bands",
            "stair-sweep",
        )
        and (ROOT / "results" / task["task_id"] / "study_metrics.json").exists()
    ]
    task = selected[0]
    reference = np.load(ROOT / (scene + ".inclined_navmesh.npz"))["points"]
    path = ROOT / (scene + ".mesh_projected-v2.npz")
    if path.exists():
        data = np.load(path)
        projected = data["points"]
        valid = data["valid"]
    else:
        mesh = _world_mesh(task)
        origins = reference + [0, 0, 0.4]
        hits, rays, triangles = mesh.ray.intersects_location(
            origins, np.tile([0, 0, -1], (len(reference), 1))
        )
        offsets = np.abs(hits[:, 2] - reference[rays, 2])
        allowed = (offsets <= 0.4) & (mesh.face_normals[triangles, 2] >= 0.5)
        best = np.full(len(reference), np.inf)
        projected = reference.copy()
        for hit, ray, distance in zip(hits[allowed], rays[allowed], offsets[allowed]):
            if distance < best[ray]:
                projected[ray] = hit
                best[ray] = distance

        valid = np.isfinite(best)
        np.savez_compressed(path, points=projected, valid=valid)

    summaries = []
    for task in selected:
        directory = ROOT / "results" / task["task_id"]
        graph = load_result(directory)
        assigned = assign_places(projected, graph_places(graph), height_tolerance=0.2)
        variant = task["provenance"]["variant"]
        surface_path = (
            ROOT
            / "surfaces"
            / (
                scene
                + "-"
                + ("baseline" if variant == "baseline-audit" else variant)
                + ".csv"
            )
        )
        surfaces = np.loadtxt(surface_path, skiprows=1, delimiter=",")
        surfaces = surfaces[surfaces[:, 3] == 1]
        distances = cKDTree(surfaces[:, :3]).query(projected[valid])[0]
        seen = (
            cKDTree(np.load(directory / "observed_surfaces.npy")).query(projected)[0]
            <= 0.2
        ) & valid
        row = {
            "variant": variant,
            "physical_reference_coverage": float(((assigned != 0) & valid).mean()),
            "observed_physical_coverage": float((assigned[seen] != 0).mean())
            if seen.any()
            else None,
            "physical_observed_fraction": float(seen.mean()),
            "matched_reference_fraction": float(valid.mean()),
            "navigation_minus_physical_height_quantiles_m": np.quantile(
                reference[valid, 2] - projected[valid, 2], [0.1, 0.5, 0.9]
            ).tolist(),
            "surface_to_physical_reference_distance_quantiles_m": np.quantile(
                distances, [0.1, 0.5, 0.9]
            ).tolist(),
        }
        summaries.append(row)
        print(scene, row, flush=True)

    (ROOT / (scene + ".mesh_probe-v2.json")).write_text(
        json.dumps(summaries, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
