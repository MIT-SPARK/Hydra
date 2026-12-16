"""Freeze a combined preset from tuning metrics, then apply the height constraint."""

import copy
import json
import subprocess

import numpy as np
import yaml
from hydra_python.datasets.tasks import task_id
from references import ROOT
from scipy.spatial.transform import Rotation


def _f1(precision, recall):
    return 2 * precision * recall / (precision + recall) if precision + recall else 0.0


def _choose(rows, variants, metric, annotations_only=False, semantic=None):
    scores = {}
    for variant in variants:
        subset = [
            row
            for row in rows
            if row["split"] == "tuning"
            and row["variant"] == variant
            and (not annotations_only or row["semantics"] == "annotations")
            and (semantic is None or row["semantics"] == semantic)
        ]
        values = [value for row in subset if (value := metric(row)) is not None]
        scores[variant] = float(np.mean(values)) if values else None

    return max(
        (key for key in scores if scores[key] is not None), key=lambda key: scores[key]
    ), scores


def _add_stair_views(task):
    if task["scene"]["dataset"] not in ("mp3d", "hm3d"):
        return

    options = task["scene"]["options"]
    poses = np.asarray(options["resolved_trajectory"])
    if np.ptp(poses[:, 1, 3]) <= 1.5:
        return

    pitch = Rotation.from_euler("x", -30, degrees=True).as_matrix()
    augmented = []
    for index, pose in enumerate(poses):
        augmented.append(pose)
        first = max(0, index - 1)
        last = min(len(poses), index + 2)
        if np.max(np.abs(poses[first:last, 1, 3] - pose[1, 3])) <= 0.03:
            continue

        downward = pose.copy()
        downward[:3, :3] = pose[:3, :3] @ pitch
        augmented.append(downward)

    augmented = np.asarray(augmented)
    path = ROOT / (task["scene"]["scene_id"] + ".stair-views.txt")
    np.savetxt(path, augmented.reshape(-1, 16))
    original = options["trajectory"]
    options["trajectory"] = {
        "type": "supplied",
        "fps": original["fps"],
        "poses": str(path),
        "convention": "habitat-camera",
    }
    options["resolved_trajectory"] = augmented.tolist()
    task["provenance"]["expected_frames"] = len(augmented)
    task["provenance"]["trajectory_refinement"] = {
        "original_frames": len(poses),
        "refined_frames": len(augmented),
        "extra_pitch_degrees": -30,
        "height_change_threshold_m": 0.03,
        "original_trajectory": original,
    }


def main():
    """Select each component on the tuning split and retain untouched validation inputs."""
    path = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in path.read_text().splitlines()]
    rows = [
        json.loads(path.read_text())
        for path in (ROOT / "results").glob("*/study_metrics.json")
    ]
    if len(rows) != len(tasks):
        raise RuntimeError(
            "Finish the pilot comparisons before freezing final settings"
        )

    if any(row.get("study_version") != 3 for row in rows):
        raise RuntimeError("All comparisons must use the final evaluator")

    objects = {}
    object_scores = {}
    for mode in ["annotations", "yoloe"]:
        objects[mode], object_scores[mode] = _choose(
            rows,
            ["baseline", "coverage", "precision", "geometry"],
            lambda row: row["objects"]["aabb"]["0.25"]["visible"]["f1"],
            semantic=mode,
        )

    places, place_scores = _choose(
        rows,
        ["baseline", "coverage", "precision", "connectivity"],
        lambda row: _f1(
            row["places"]["footprint_precision"], row["places"]["reference_coverage"]
        ),
        annotations_only=True,
    )
    regions, region_scores = _choose(
        rows,
        ["baseline", "coverage", "precision"],
        lambda row: row["regions"].get("hovsg_overlap", {}).get("f1"),
    )
    sources = {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ["hydra", "khronos", "spark_dsg", "semantic_inference"]
    }
    dirty = subprocess.check_output(
        ["git", "-C", "src/hydra", "status", "--porcelain"], text=True
    )
    if dirty.strip():
        raise RuntimeError(
            "Commit the reviewed height constraint before freezing final source revisions"
        )

    if sources["hydra"] == tasks[0]["provenance"]["sources"]["hydra"]:
        raise RuntimeError(
            "Build and commit the height constraint before the final batch"
        )

    build = json.loads((ROOT / "build_revision.json").read_text())
    if build["sources"] != sources:
        raise RuntimeError(
            "Record the newly built source revisions before planning the final batch"
        )

    selection = {
        "objects": objects,
        "places": places,
        "regions": regions,
        "object_scores": object_scores,
        "place_scores": place_scores,
        "region_scores": region_scores,
        "region_height_span_m": 0.75,
        "stair_slope_override": 3.0,
        "trajectory_refinement": "Extra downward 30 degree views on height-changing segments of multi-floor Habitat routes",
        "selection_scope": "Tuning scenes only; object settings are selected independently for annotations and YOLOE, with equal dataset weights; place geometry uses the four annotation pilots; region overlap uses MP3D and HM3D",
        "sources": sources,
    }
    final = []
    for original in tasks:
        if original["provenance"]["variant"] != "baseline":
            continue

        dataset = original["scene"]["dataset"]
        scene = original["scene"]["scene_id"]
        semantic = original["semantics"]["type"]
        object_task = next(
            t
            for t in tasks
            if t["scene"]["scene_id"] == scene
            and t["semantics"]["type"] == semantic
            and t["provenance"]["variant"] == objects[semantic]
        )
        place_task = next(
            t
            for t in tasks
            if t["scene"]["dataset"] == dataset
            and t["provenance"]["split"] == "tuning"
            and t["semantics"]["type"] == "annotations"
            and t["provenance"]["variant"] == places
        )
        region_task = next(
            t
            for t in tasks
            if t["scene"]["scene_id"] == scene
            and t["semantics"]["type"] == semantic
            and t["provenance"]["variant"] == regions
        )
        task = copy.deepcopy(original)
        for key in ["tracker", "object_extractor"]:
            task["hydra"]["active_window"][key] = copy.deepcopy(
                object_task["hydra"]["active_window"][key]
            )

        task["hydra"]["frontend"]["traversability_places"] = copy.deepcopy(
            place_task["hydra"]["frontend"]["traversability_places"]
        )
        task["hydra"]["frontend"]["traversability_places"]["clustering"][
            "max_slope"
        ] = 3.0
        _add_stair_views(task)
        task["hydra"]["backend"]["update_functors"]["regions"] = copy.deepcopy(
            region_task["hydra"]["backend"]["update_functors"]["regions"]
        )
        task["hydra"]["backend"]["update_functors"]["regions"]["clustering"][
            "max_height_span_m"
        ] = 0.75
        task["provenance"].update(
            sources=sources,
            variant="multifloor",
            component_choices=selection,
            based_on=original["task_id"],
        )
        task["task_id"] = task_id(task)
        final.append(task)

    existing = {task["task_id"] for task in tasks}
    tasks.extend(task for task in final if task["task_id"] not in existing)
    path.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    (ROOT / "final-tasks.jsonl").write_text(
        "".join(json.dumps(task) + "\n" for task in final)
    )
    (ROOT / "final-selection.json").write_text(json.dumps(selection, indent=2))
    for dataset in ["mp3d", "hm3d", "scannet", "3rscan"]:
        task = next(
            task
            for task in final
            if task["scene"]["dataset"] == dataset
            and task["semantics"]["type"] == "yoloe"
        )
        (ROOT / ("tuned-" + dataset + ".yaml")).write_text(
            yaml.safe_dump(task["hydra"], sort_keys=False)
        )

    for task in final:
        if task["provenance"]["split"] == "tuning":
            filename = (
                "tuned-"
                + task["scene"]["dataset"]
                + "-"
                + task["semantics"]["type"]
                + ".yaml"
            )
            (ROOT / filename).write_text(yaml.safe_dump(task["hydra"], sort_keys=False))

    print(json.dumps(selection, indent=2), flush=True)
    print("Final comparisons", len(final), "total", len(tasks), flush=True)


if __name__ == "__main__":
    main()
