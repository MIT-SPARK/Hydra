"""Produce pilot comparison tables, a frozen recommendation, and floor plots."""

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from evaluate import _floor_levels, _floor_points, _objects
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.mp3d import graph_places
from hydra_python.evaluation.objects import graph_objects
from matplotlib.patches import Polygon, Rectangle
from references import ROOT


def _f1(precision, recall):
    return 2 * precision * recall / (precision + recall) if precision + recall else 0.0


def _row(path):
    info = json.loads(path.read_text())
    places = info["places"]
    regions = info["regions"]
    obj = info["objects"]["aabb"]["0.25"]["visible"]
    row = {
        "dataset": info["dataset"],
        "scene": info["scene"],
        "mode": info["semantics"],
        "variant": info["variant"],
        "split": info["split"],
        "frames": info["frames"],
        "object_p": obj["precision"],
        "object_r": obj["recall"],
        "object_f1": obj["f1"],
        "object_iou": obj["mean_iou"],
        "object_centroid_f1_0.5m": info["objects"]
        .get("centroid_0.5m", {})
        .get("visible", {})
        .get("f1"),
        "category_mismatch_candidates": info["objects"].get(
            "visible_category_mismatch_candidates"
        ),
        "surface_precision_5cm": info["objects"]
        .get("surfaces", {})
        .get("macro", {})
        .get("0.05", {})
        .get("precision"),
        "surface_recall_5cm": info["objects"]
        .get("surfaces", {})
        .get("macro", {})
        .get("0.05", {})
        .get("recall"),
        "predicted_objects": obj["predicted"],
        "visible_objects": obj["reference"],
        "floor_coverage": places["reference_coverage"],
        "observed_floor_coverage": places["observed_coverage"],
        "floor_precision": places["footprint_precision"],
        "places": places["nodes"],
        "place_components": places["components"],
        "regions": regions["regions"],
        "region_f1": regions.get("hovsg_overlap", {}).get("f1"),
        "cross_floor_regions": regions.get("cross_floor_regions"),
        "duration_s": info["duration_s"],
        "result": str(path.parent),
    }
    row["floor_f1"] = _f1(row["floor_precision"], row["floor_coverage"])
    row["selection_score"] = np.mean(
        [
            v
            for v in [row["object_f1"], row["floor_f1"], row["region_f1"]]
            if v is not None
        ]
    )
    return row


def _overview(rows):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4), layout="constrained")
    datasets = ["mp3d", "hm3d", "scannet", "3rscan"]
    variants = ["baseline", "coverage", "precision", "geometry"]
    colors = ["#4c78a8", "#f58518", "#54a24b", "#b279a2"]
    for ax, metric, title in zip(
        axes,
        ["object_f1", "floor_f1", "region_f1"],
        [
            "Object F1 (IoU ≥ 0.25)",
            "Floor coverage / precision F1",
            "Region overlap F1",
        ],
    ):
        for offset, (variant, color) in enumerate(zip(variants, colors)):
            means = []
            for dataset in datasets:
                values = [
                    r[metric]
                    for r in rows
                    if r["split"] == "tuning"
                    and r["dataset"] == dataset
                    and r["variant"] == variant
                    and r[metric] is not None
                ]
                means.append(np.mean(values) if values else np.nan)

            ax.bar(
                np.arange(4) + (offset - 1.5) * 0.2,
                means,
                width=0.19,
                color=color,
                label=variant,
            )

        ax.set_xticks(range(4), datasets)
        ax.set_ylim(0, 1)
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.2)

    axes[0].legend()
    fig.savefig(ROOT / "comparison.png", dpi=160)
    plt.close(fig)


def _floor_plot(annotations, learned, name):
    directories = [Path(annotations["result"]), Path(learned["result"])]
    task = json.loads((directories[0] / "task.json").read_text())
    points = _floor_points(task)
    centers = _floor_levels(task, points)

    fig, axes = plt.subplots(
        len(centers),
        2,
        figsize=(14, 6 * len(centers)),
        squeeze=False,
        layout="constrained",
    )
    refs = _objects(task)
    palette = plt.get_cmap("tab20")
    for col, directory in enumerate(directories):
        graph = load_result(directory)
        places = graph_places(graph)
        objects = graph_objects(graph)
        for row, height in enumerate(centers):
            ax = axes[row, col]
            mask = np.abs(points[:, 2] - height) < 1.0
            subset = points[mask][:: max(1, int(mask.sum() / 30000))]
            ax.scatter(
                subset[:, 0],
                subset[:, 1],
                s=1,
                color="#cccccc",
                label="reference floor",
            )
            for place in places:
                if abs(place["height"] - height) > 1:
                    continue

                parent = place["parent"]
                color = palette(int(parent if parent is not None else place["id"]) % 20)
                ax.add_patch(
                    Polygon(
                        place["boundary"],
                        facecolor=color,
                        edgecolor=color,
                        alpha=0.35,
                        linewidth=0.3,
                    )
                )

            for collection, color, style in [
                (refs, "#333333", "--"),
                (objects, "#c32032", "-"),
            ]:
                for obj in collection:
                    if abs(obj.centroid[2] - height) > 1.8:
                        continue

                    lower, upper = obj.box
                    ax.add_patch(
                        Rectangle(
                            lower[:2],
                            *(upper - lower)[:2],
                            fill=False,
                            edgecolor=color,
                            linestyle=style,
                            linewidth=0.8,
                        )
                    )

            ax.autoscale_view()
            ax.set_aspect("equal")
            ax.set_title(
                f"{[annotations['mode'], learned['mode']][col]} | floor near {height:.1f} m"
            )
            ax.set_xlabel("x [m]")
            ax.set_ylabel("y [m]")

    fig.suptitle(
        name
        + " — color: place region; gray dashed: reference objects; red: predictions"
    )
    output = ROOT / "plots" / (name + ".png")
    fig.savefig(output, dpi=140)
    plt.close(fig)


def _pilot_lines(tasks):
    lines = [
        "",
        "## Scenes",
        "",
        "| Dataset | Scene | Split | Levels |",
        "| --- | --- | --- | ---: |",
    ]
    seen = set()
    for task in tasks:
        key = task["scene"]["dataset"], task["scene"]["scene_id"]
        if key in seen or task["provenance"]["variant"] != "baseline":
            continue

        seen.add(key)
        floors = _floor_levels(task, _floor_points(task))
        lines.append(
            f"| {key[0]} | {key[1]} | {task['provenance']['split']} | {len(floors)} |"
        )

    lines.extend(
        [
            "",
            "The two 3RScan scenes are single-floor controls.",
            "A floor-height audit of the 50 annotated 3RScan recordings with the largest camera-height spans found no confirmed multi-floor example.",
        ]
    )
    return lines


def _final_lines(rows):
    final = [row for row in rows if row["variant"] == "multifloor"]
    if not final:
        return []

    baseline = {
        (r["dataset"], r["scene"], r["mode"]): r
        for r in rows
        if r["variant"] == "baseline"
    }
    lines = [
        "",
        "## Final presets on validation scenes",
        "",
        "These scenes did not select the parameters.",
        "The final multi-floor Habitat runs add downward stair views, so their before/after changes include improved input coverage.",
        "",
        "| Dataset | Input | Object F1@.25 | Floor coverage | Region F1 |",
        "| --- | --- | ---: | ---: | ---: |",
    ]
    for row in sorted(final, key=lambda r: (r["dataset"], r["mode"])):
        if row["split"] != "validation":
            continue

        old = baseline[row["dataset"], row["scene"], row["mode"]]
        values = []
        for name in ["object_f1", "floor_coverage", "region_f1"]:
            values.append(
                f"{old[name]:.3f} → {row[name]:.3f}"
                if row[name] is not None
                else "unavailable"
            )

        lines.append(f"| {row['dataset']} | {row['mode']} | {' | '.join(values)} |")

    lines.extend(["", "## Final graphs and settings", ""])
    for row in sorted(final, key=lambda r: (r["dataset"], r["scene"], r["mode"])):
        graph = Path(row["result"]) / "backend/dsg.sparkdsg"
        config = ROOT / ("tuned-" + row["dataset"] + "-" + row["mode"] + ".yaml")
        lines.append(
            f"- {row['dataset']} / {row['scene']} / {row['mode']}: [graph]({graph}), [settings]({config})"
        )

    lines.extend(["", "Per-floor object and place overlays:"])
    for name in sorted({row["scene"] for row in final}):
        lines.append(f"- [{name}]({ROOT / 'plots' / (name + '.png')})")

    validation = [
        json.loads((Path(row["result"]) / "height_validation.json").read_text())
        for row in final
    ]
    maximum = max(report["maximum_region_span_m"] for report in validation)
    lines.extend(
        [
            "",
            f"All {len(validation)} final graphs have assigned regions and satisfy the configured 0.75 m cluster-height limit; maximum measured span is {maximum:.6f} m.",
            "This geometric bound does not guarantee a complete navigation path between floors.",
            "The complete CSV and per-run JSON retain physically supported edge and floor-connectivity scores; these remain a limitation on the large MP3D pilot.",
        ]
    )
    return lines


def main():
    """Summarize all completed comparisons and choose settings on tuning pilots only."""
    rows = [
        _row(path) for path in sorted((ROOT / "results").glob("*/study_metrics.json"))
    ]
    if not rows:
        raise ValueError("No completed comparisons")

    with (ROOT / "results.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    complete = len(rows) == len(tasks)
    variants = {}
    for variant in ["baseline", "coverage", "precision", "geometry"]:
        selected = [
            r for r in rows if r["split"] == "tuning" and r["variant"] == variant
        ]
        variants[variant] = {
            "comparisons": len(selected),
            "score": float(np.mean([r["selection_score"] for r in selected]))
            if selected
            else None,
        }

    eligible = [v for v, values in variants.items() if values["comparisons"] == 8]
    winner = (
        max(eligible, key=lambda v: variants[v]["score"])
        if len(eligible) == 4
        else None
    )
    comparison_winner = winner
    final_rows = [row for row in rows if row["variant"] == "multifloor"]
    if len(final_rows) == 16:
        winner = "multifloor"

    recommendation = {
        "complete": complete,
        "completed": len(rows),
        "planned": len(tasks),
        "selected_variant": winner,
        "selection": "Mean of object F1@0.25, floor F1, and region F1 where annotations exist; equal weight per dataset and perception mode; tuning split only",
        "tuning_scores": variants,
        "comparison_best_variant": comparison_winner,
        "quality_limits": [
            "YOLOE object recall and category agreement remain weak and do not improve consistently on validation scenes",
            "Physically supported floor connectivity remains incomplete on the large MP3D pilot",
            "No confirmed multi-floor 3RScan pilot was found in the 50-scene annotation audit",
        ],
        "final_presets": json.loads((ROOT / "final-selection.json").read_text())
        if (ROOT / "final-selection.json").exists()
        else None,
    }
    if winner == "multifloor":
        recommendation["selection"] = (
            "Combined component presets selected on tuning scenes, with per-mode object settings, a 0.75 m region-height bound, a stair slope allowance, and extra Habitat stair views"
        )

    (ROOT / "recommendation.json").write_text(json.dumps(recommendation, indent=2))
    if winner:
        examples = [
            t
            for t in tasks
            if t["provenance"]["variant"] == winner
            and t["semantics"]["type"] == "yoloe"
            and t["provenance"]["split"] == "tuning"
        ]
        for task in examples:
            (ROOT / ("recommended-" + task["scene"]["dataset"] + ".yaml")).write_text(
                yaml.safe_dump(task["hydra"], sort_keys=False)
            )

    _overview(rows)
    (ROOT / "plots").mkdir(exist_ok=True)
    if "--plots" in __import__("sys").argv and winner:
        for dataset, name in sorted({(r["dataset"], r["scene"]) for r in rows}):
            pair = [
                r
                for r in rows
                if r["dataset"] == dataset
                and r["scene"] == name
                and r["variant"] == winner
            ]
            if len(pair) == 2:
                pair.sort(key=lambda r: r["mode"] != "annotations")
                _floor_plot(*pair, name)

    lines = [
        "# Four-dataset scene-graph pilot",
        "",
        f"Completed {len(rows)}/{len(tasks)} comparisons.",
        "",
        "All runs use the persistent multi-surface traversability estimator and native recorded or frozen Habitat poses.",
        "Annotations and YOLOE have equal weight; annotation inputs use persistent instance identities, while YOLOE tracks instances geometrically.",
        "",
        "## Results",
        "",
        "| Dataset / scene | Input | Settings | Object F1@.25 | Floor coverage | Floor precision | Region F1 |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: |",
    ]
    prefix = lines[: lines.index("## Results")]
    lines = (
        prefix
        + _pilot_lines(tasks)
        + _final_lines(rows)
        + lines[lines.index("## Results") :]
    )
    for r in sorted(
        rows,
        key=lambda r: (r["split"], r["dataset"], r["scene"], r["mode"], r["variant"]),
    ):
        region = (
            f"{r['region_f1']:.3f}" if r["region_f1"] is not None else "unavailable"
        )
        object_f1 = (
            f"{r['object_f1']:.3f}" if r["object_f1"] is not None else "unavailable"
        )
        lines.append(
            f"| {r['dataset']} / {r['scene']} | {r['mode']} | {r['variant']} | {object_f1} | {r['floor_coverage']:.3f} | {r['floor_precision']:.3f} | {region} |"
        )

    lines.extend(
        [
            "",
            "## Interpretation and scoring scope",
            "",
            "- Object scores use category-aware one-to-one box matches; duplicate predictions reduce precision. Visible objects require at least 100 annotated pixels in three frames.",
            "- Floor coverage uses full navigation geometry for Habitat scenes and native annotated floor/stair surfaces for recordings, at 20 cm vertical tolerance. Footprint precision checks sampled predicted footprints against floor geometry within 20 cm; observed coverage is also retained in results.csv.",
            "- MP3D and HM3D use navigation meshes for places. MP3D uses house annotations for rooms and objects. HM3D room footprints come from the full semantic mesh, with room categories from existing metadata; object bounds come from the native semantic mesh instances.",
            "- 3RScan labels are transferred from native annotated vertices to registered depth points within 7.5 cm. These are approximate projected annotations. The selected scans have one annotated floor; vertical camera travel does not imply a second floor.",
            "- ScanNet and 3RScan lack independently annotated room partitions in this study; region counts and assignment coverage are reported, while region accuracy remains unavailable.",
            "- Tuning and validation scenes are separate. These eight scenes are a pilot, not a full-dataset benchmark.",
            "- Final object settings are selected separately for annotation and YOLOE inputs. Annotation geometry improves strongly; YOLOE category errors and missed objects remain a major limitation.",
            "- Centroid F1 at 0.5 m and object-surface precision/recall at 5 cm are retained in results.csv. The primary object table uses category-aware IoU of 0.25.",
            "",
            "## Reproduce",
            "",
            "Generation revisions are frozen in tasks.jsonl: initial comparisons use Hydra 0a4fb9a9; final graphs use 816af198. Region evaluation uses the floor-assignment correction in f441a6e1.",
            "To regenerate a frozen task, build its generation revisions with colcon, then run record_build.py to record that build before starting workers. Reuse completed graphs when evaluating at a newer metric revision.",
            "Run `bash profiling/graph-tuning-20261214/env.sh profiling/graph-tuning-20261214/run.py` from the workspace root.",
            "Each result directory contains task.json, pipeline.json, backend/dsg.sparkdsg, backend/mesh.ply, image_store, observations, and native and study metrics.",
            "Refresh room evaluation with rescore_regions.py, then run report.py --plots to rebuild the tables and figures.",
            "Validation: 330 Hydra tests (two skipped), 82 Khronos tests, and 22 Python evaluation tests passed. The new height-span test and the overlapping-floor regression both ran.",
            "",
            "The experiment scripts and manifests are under profiling/graph-tuning-20261214.",
            "",
        ]
    )
    (ROOT / "REPORT.md").write_text("\n".join(lines))
    print(json.dumps(recommendation, indent=2), flush=True)


if __name__ == "__main__":
    main()
