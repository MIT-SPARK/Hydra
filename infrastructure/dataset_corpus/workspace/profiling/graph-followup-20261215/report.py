"""Summarize the follow-up sweep and its independently measured diagnostics."""

import csv
import hashlib
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from associations import evaluate_associations
from hydra_python.datasets.artifacts import load_result

ROOT = Path(__file__).resolve().parent


def _verify_graph(task, directory):
    graph = load_result(directory)
    places = list(graph.get_layer("PLACES").nodes)
    if not places:
        raise RuntimeError("Generated graph has no places")

    heights = {}
    for node in places:
        parent = node.get_parent()
        if parent is not None:
            heights.setdefault(parent, []).append(float(node.attributes.position[2]))

    if not heights:
        raise RuntimeError("Generated graph has no assigned regions")

    maximum = max(max(values) - min(values) for values in heights.values())
    limit = task["hydra"]["backend"]["update_functors"]["regions"]["clustering"][
        "max_height_span_m"
    ]
    if maximum > limit + 1.0e-4:
        raise RuntimeError("Generated region exceeds the configured height span")

    return {
        "places": len(places),
        "assigned_regions": len(heights),
        "maximum_region_height_span_m": maximum,
    }


def _validation(rows, tasks):
    selection_path = ROOT / "selection.json"
    if not selection_path.exists():
        return []

    pilot = ROOT.parent / "graph-tuning-20261214"
    original = [
        json.loads(line)
        for line in (pilot / "final-tasks.jsonl").read_text().splitlines()
    ]
    lines = [
        "",
        "## Validation of training-selected changes",
        "",
        "Selection uses tuning F1 only. Changed settings are checked on the original validation scenes; these are the same validation scenes used in the pilot, not newly sampled scenes.",
        "A changed setting is recommended only when validation F1 improves and recall does not decrease. The sample remains one validation scene per dataset.",
        "",
        "| Dataset | Confidence | Observations / hits | Validation precision | Validation recall | Validation F1 | Decision |",
        "| --- | ---: | --- | ---: | ---: | ---: | --- |",
    ]
    recommendations = []
    graph_links = []
    for entry in json.loads(selection_path.read_text()):
        baseline = next(
            task
            for task in original
            if task["scene"]["dataset"] == entry["dataset"]
            and task["semantics"]["type"] == "yoloe"
            and task["provenance"]["split"] == "validation"
        )
        baseline_metrics = json.loads(
            (pilot / "results" / baseline["task_id"] / "study_metrics.json").read_text()
        )["objects"]["aabb"]["0.25"]["visible"]
        chosen = baseline
        selected = None
        if "validation_task_id" in entry:
            selected_task = next(
                task for task in tasks if task["task_id"] == entry["validation_task_id"]
            )
            selected = next(
                (
                    row
                    for row in rows
                    if row["directory"].endswith(selected_task["task_id"])
                ),
                None,
            )
            if selected is None:
                lines.append(
                    f"| {entry['dataset']} | pending | pending | pending | pending | pending | pending |"
                )
                continue

            improved = (
                selected["object_f1"] > baseline_metrics["f1"]
                and selected["object_recall"] >= baseline_metrics["recall"]
            )
            if improved:
                chosen = selected_task

            decision = "Use changed settings" if improved else "Retain control"
            values = [
                f"{baseline_metrics[key]:.3f} → {selected['object_' + key]:.3f}"
                for key in ("precision", "recall", "f1")
            ]
            confidence = selected["confidence"]
            confirmations = f"{selected['confirmation']} / {selected['voxel_hits']}"
            graph_links.append(
                f"- [{entry['dataset']} tested validation graph]({selected['directory']}/backend/dsg.sparkdsg)"
            )
        else:
            decision = "Retain control; sweep did not improve tuning F1"
            values = [
                f"{baseline_metrics[key]:.3f}" for key in ("precision", "recall", "f1")
            ]
            confidence = 0.25
            confirmations = "5 / 5"

        lines.append(
            f"| {entry['dataset']} | {confidence:.2f} | {confirmations} | {' | '.join(values)} | {decision} |"
        )
        preset = ROOT / ("recommended-object-" + entry["dataset"] + ".yaml")
        preset.write_text(
            yaml.safe_dump(
                {"hydra": chosen["hydra"], "semantics": chosen["semantics"]},
                sort_keys=False,
            )
        )
        recommendations.append(
            {
                **entry,
                "decision": decision,
                "preset": str(preset),
                "baseline_validation": baseline_metrics,
                "selected_validation": selected,
            }
        )

    lines.extend(
        [
            "",
            "Recommended object presets contain both the Hydra configuration and the corresponding semantic inference settings.",
            "Retained controls indicate that this sweep did not establish a better setting; they do not establish acceptable learned accuracy. The unchanged 3RScan validation control still has zero object F1.",
            "",
            *[
                f"- [{entry['dataset']} preset]({entry['preset']})"
                for entry in recommendations
            ],
            "",
            *graph_links,
            "",
        ]
    )
    (ROOT / "recommendation.json").write_text(json.dumps(recommendations, indent=2))
    return lines


def _row(task, directory):
    metrics = json.loads((directory / "study_metrics.json").read_text())
    objects = metrics["objects"]["aabb"]["0.25"]["visible"]
    associations = evaluate_associations(task, directory, metrics)
    result = {
        "dataset": metrics["dataset"],
        "scene": metrics["scene"],
        "variant": metrics["variant"],
        "experiment": task["provenance"].get(
            "experiment",
            "coupled" if task["semantics"]["type"] == "yoloe" else "stairs",
        ),
        "voxel_hits": task["hydra"]["active_window"]["tracker"]["min_voxel_hits"],
        "confidence": task["semantics"].get("model", {}).get("confidence_threshold"),
        "confirmation": task["hydra"]["active_window"]["tracker"][
            "min_num_observations"
        ],
        "object_precision": objects["precision"],
        "object_recall": objects["recall"],
        "object_f1": objects["f1"],
        "duplicates": objects["duplicate_rate"],
        "predicted": objects["predicted"],
        "visible": objects["reference"],
        "category_mismatch_candidates": metrics["objects"][
            "visible_category_mismatch_candidates"
        ],
        "floor_coverage": metrics["places"]["reference_coverage"],
        "floor_precision": metrics["places"]["footprint_precision"],
        "region_f1": metrics["regions"].get("hovsg_overlap", {}).get("f1"),
        "directory": str(directory),
        "category_agnostic_f1": associations["iou_0.25"]["category_agnostic"]["f1"],
        "category_agnostic_matched": associations["iou_0.25"]["category_agnostic"][
            "matched"
        ],
        "category_agnostic_centroid_f1": associations["centroid_0.5m"][
            "category_agnostic"
        ]["f1"],
    }
    path = directory / "detection_stages.json"
    if path.exists():
        stages = json.loads(path.read_text())["objects"]
        visible_ids = [
            str(row["reference_id"])
            for row in metrics["objects"]["visible_diagnostics"]
        ]
        for reference in metrics["objects"]["visible_diagnostics"]:
            stage = stages.get(str(reference["reference_id"]))
            if stage is not None and stage["label"] != reference["label"]:
                raise RuntimeError(
                    "Stage diagnostic taxonomy disagrees with native reference"
                )
        for stage in (
            "mask_any_category_frames",
            "mask_same_category_frames",
            "filter_surviving_frames",
        ):
            result[stage + "_objects"] = sum(
                stages.get(key, {}).get(stage, 0) > 0 for key in visible_ids
            )
            result[stage + "_confirmed_objects"] = sum(
                stages.get(key, {}).get(stage, 0) >= result["confirmation"]
                for key in visible_ids
            )

        result["stage_objects_recorded"] = sum(key in stages for key in visible_ids)
        if (
            task["semantics"]["type"] == "yoloe"
            and result["stage_objects_recorded"] != objects["reference"]
        ):
            raise RuntimeError(
                "Stage diagnostics are missing visible reference objects"
            )

    return result


def main():
    """Write complete metrics, sweep plots, and a report with explicit limitations."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    rows = []
    verified = []
    for task in tasks:
        directory = ROOT / "results" / task["task_id"]
        if not (directory / "study_metrics.json").exists():
            continue

        rows.append(_row(task, directory))
        recorded = json.loads((directory / "task.json").read_text())
        if recorded != task:
            raise RuntimeError("Published task differs from frozen manifest")

        files = {}
        for name in (
            "backend/dsg.sparkdsg",
            "backend/mesh.ply",
            "study_metrics.json",
            "detection_stages.json",
            "association_diagnostics.json",
        ):
            path = directory / name
            files[name] = hashlib.sha256(path.read_bytes()).hexdigest()

        verified.append(
            {
                "task_id": task["task_id"],
                "files": files,
                "graph_checks": _verify_graph(task, directory),
            }
        )

    if not rows:
        print("NO_COMPLETED_RUNS")
        return

    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (ROOT / "results.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    object_rows = [row for row in rows if row["experiment"] == "coupled"]
    lines = [
        "# Object recall and stair follow-up",
        "",
        f"Completed {len(rows)}/{len(tasks)} new comparisons.",
        "",
        "The sweep uses the four original tuning scenes. Selected changes are subsequently checked on the original validation scenes; these results do not establish generalization beyond the small pilot.",
        "Camera poses, images, category prompts, object geometry, and region settings are held fixed within each object scene.",
        "The main sweep changes min_num_observations and min_voxel_hits together; a focused follow-up changes observation count while retaining five voxel hits.",
        "",
        "## Object confidence and confirmation sweep",
        "",
        "Each aggregate weights the four datasets equally. F1 uses category-aware one-to-one 3D IoU ≥0.25.",
        "",
        "| Confidence | Confirmation | Scenes | Precision | Recall | F1 | Duplicate rate |",
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    insertion = lines.index("## Object confidence and confirmation sweep")
    lines[insertion:insertion] = _validation(rows, tasks) + [""]
    aggregate = []
    for confidence in (0.25, 0.15, 0.10):
        for confirmation in (5, 3, 2):
            subset = [
                row
                for row in object_rows
                if row["confidence"] == confidence
                and row["confirmation"] == confirmation
            ]
            if not subset:
                continue

            entry = {
                "confidence": confidence,
                "confirmation": confirmation,
                "scenes": len(subset),
            }
            entry.update(
                {
                    key: float(np.mean([row[key] for row in subset]))
                    for key in (
                        "object_precision",
                        "object_recall",
                        "object_f1",
                        "duplicates",
                    )
                }
            )
            aggregate.append(entry)
            lines.append(
                f"| {confidence:.2f} | {confirmation} | {len(subset)} | {entry['object_precision']:.3f} | {entry['object_recall']:.3f} | {entry['object_f1']:.3f} | {entry['duplicates']:.3f} |"
            )

    complete = [row for row in aggregate if row["scenes"] == 4]
    if complete:
        best = max(complete, key=lambda row: row["object_f1"])
        lines.extend(
            [
                "",
                f"Best complete tuning configuration: confidence {best['confidence']:.2f}, confirmation {best['confirmation']}; mean F1 {best['object_f1']:.3f}.",
            ]
        )

    lines.extend(
        [
            "",
            f"[Object sweep plot]({ROOT / 'object_sweep.png'}).",
            "",
            "Category-agnostic one-to-one IoU and centroid scores are retained in results.csv and association_diagnostics.json. They measure localization with category constraints removed; they are not the primary accuracy score.",
        ]
    )
    decoupled = [row for row in rows if row["experiment"] == "decoupled"]
    if decoupled:
        lines.extend(
            [
                "",
                "## Observation confirmation with fixed voxel support",
                "",
                "Confidence remains 0.25 and voxel hits remain five. Only min_num_observations changes from five to three.",
                "",
                "| Dataset | Observations | Voxel hits | Precision | Recall | F1 |",
                "| --- | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for row in decoupled:
            baseline = next(
                (
                    candidate
                    for candidate in object_rows
                    if candidate["dataset"] == row["dataset"]
                    and candidate["confirmation"] == 5
                    and candidate["confidence"] == 0.25
                ),
                None,
            )
            for item in [baseline, row]:
                if item is not None:
                    lines.append(
                        f"| {item['dataset']} | {item['confirmation']} | {item['voxel_hits']} | {item['object_precision']:.3f} | {item['object_recall']:.3f} | {item['object_f1']:.3f} |"
                    )

    lines.extend(
        [
            "",
            "## Detection-stage evidence",
            "",
            "A mask provides evidence when one predicted instance covers at least 25% of the valid annotated target pixels in a frame; the target must have at least 100 pixels.",
            "The table counts visible reference objects with evidence in at least one frame. The ≥5-frame column counts correct-category evidence surviving basic filtering in five or more frames; this is an upper bound on confirmation opportunities, not an observed native track count.",
            "A generous pixel-coverage diagnostic does not imply a correct mask or a stable track.",
            "The filtering approximation includes depth range, excluded categories, and minimum point count. Native outlier, volume, tracking, and extraction losses remain combined downstream.",
            "",
            "| Dataset | Confidence | Visible GT | Any-category mask | Correct-category mask | After basic filters | ≥5 frames | Final 3D matches | Category-agnostic 3D matches |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for row in object_rows:
        if row["confirmation"] != 5:
            continue

        count = round(row["object_recall"] * row["visible"])
        lines.append(
            f"| {row['dataset']} | {row['confidence']:.2f} | {row['visible']} | {row.get('mask_any_category_frames_objects')} | {row.get('mask_same_category_frames_objects')} | {row.get('filter_surviving_frames_objects')} | {row.get('filter_surviving_frames_confirmed_objects')} | {count} | {row['category_agnostic_matched']} |"
        )

    lines.extend(
        [
            "",
            "## Stair resolution comparison",
            "",
            "Annotation inputs use identical frozen poses, including the existing downward stair views. Only reconstruction voxel size changes from 0.10 to 0.05 m; truncation stays at 0.30 m.",
            "An edge is supported only when every sample along its straight segment has navigation-mesh support within 0.20 m vertically. Samples are spaced at most 0.10 m apart.",
            "This support check does not establish full robot-body clearance. The voxel-size comparison also changes estimator sampling while keeping its meter-valued settings fixed.",
            "",
            "| Scene | Phase | Voxels | Unsupported edges | Supported floor pairs | Floor coverage | Region F1 | Graph |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
        ]
    )
    path = ROOT / "stair_comparison.json"
    if path.exists():
        stair_entries = json.loads(path.read_text())
        for entry in stair_entries:
            for row in entry["pairs"]:
                connection = row["physical_floor_connectivity"]
                study = json.loads(
                    (Path(row["directory"]) / "study_metrics.json").read_text()
                )
                coverage = study["places"]["reference_coverage"]
                region_f1 = study["regions"]["hovsg_overlap"]["f1"]
                lines.append(
                    f"| {entry['scene']} | {entry.get('split', 'tuning')} | {row['resolution_m']:.2f} m | {row['unsupported_edge_fraction']:.3f} | {connection['recovered_floor_connections']}/{connection['expected_floor_connections']} | {coverage:.3f} | {region_f1:.3f} | [graph]({row['directory']}/backend/dsg.sparkdsg) |"
                )

        for entry in stair_entries:
            lines.extend(
                [
                    "",
                    "### " + entry["scene"],
                    "",
                    *[
                        f"- [Stair side view {index}]({plot})"
                        for index, plot in enumerate(entry["plots"])
                    ],
                    "",
                ]
            )
            lines.extend(
                [
                    "",
                    "| Stair area | Voxels | Reconstructed stair samples | Place-covered stair samples | Unsupported local edges |",
                    "| ---: | ---: | ---: | ---: | ---: |",
                ]
            )
            for index, area in enumerate(entry.get("stair_areas", [])):
                for row in area["resolutions"]:
                    reconstructed = row["reconstruction_vertex_coverage_20cm"]
                    covered = row["place_coverage_20cm"]
                    if reconstructed is None:
                        continue

                    lines.append(
                        f"| {index} | {row['resolution_m']:.2f} m | {reconstructed:.3f} | {covered:.3f} | {row['unsupported_local_edges']}/{row['local_edges']} |"
                    )

            lines.extend(
                [
                    "",
                    "Stair samples are navigation-mesh points more than 25 cm from a declared floor elevation, near height-changing route segments.",
                    "Reconstruction coverage uses nearest reconstructed vertices within 20 cm; place coverage uses native place footprints within 20 cm vertically. These local diagnostics do not assert a traversable path.",
                ]
            )

    lines.extend(
        [
            "",
            "## Artifacts and reproduction",
            "",
            f"[Complete metrics]({ROOT / 'results.csv'}), [frozen tasks]({ROOT / 'tasks.jsonl'}), [artifact hashes]({ROOT / 'verification.json'}).",
            "Native graphs and meshes, per-object frame evidence, full object metrics, and floor/region metrics are retained in each result directory.",
            "Run from the workspace root using `bash profiling/graph-tuning-20261214/env.sh profiling/graph-followup-20261215/run.py`.",
            "The optional secondary.py worker handles remaining tasks in reverse order; per-task locks prevent duplicate publication.",
            "After generation, run stairs.py followed by report.py through the same environment script.",
            "No production defaults are changed by this experiment. Native sources and installed libraries are the verified pilot build; no native code was changed.",
            "",
        ]
    )
    (ROOT / "REPORT.md").write_text("\n".join(lines))
    (ROOT / "verification.json").write_text(
        json.dumps(
            {"completed": len(rows), "planned": len(tasks), "artifacts": verified},
            indent=2,
        )
    )
    (ROOT / "aggregate.json").write_text(json.dumps(aggregate, indent=2))
    if object_rows:
        fig, axes = plt.subplots(1, 3, figsize=(12, 4))
        for ax, metric in zip(axes, ("object_precision", "object_recall", "object_f1")):
            for confirmation in (5, 3, 2):
                values = sorted(
                    (row for row in complete if row["confirmation"] == confirmation),
                    key=lambda row: row["confidence"],
                )
                ax.plot(
                    [row["confidence"] for row in values],
                    [row[metric] for row in values],
                    marker="o",
                    label=f"{confirmation} observations/hits",
                )

            ax.set_title(metric.replace("object_", "").capitalize())
            ax.set_xlabel("YOLOE confidence")
            ax.grid(alpha=0.2)

        axes[0].legend(fontsize=8)
        fig.suptitle("Equal dataset weights; original tuning scenes")
        fig.tight_layout()
        fig.savefig(ROOT / "object_sweep.png", dpi=150)
        plt.close(fig)

    print("VERIFIED", len(rows), "/", len(tasks), flush=True)


if __name__ == "__main__":
    main()
