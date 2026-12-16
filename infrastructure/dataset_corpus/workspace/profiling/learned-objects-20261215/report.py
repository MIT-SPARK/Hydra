"""Verify experiment artifacts and summarize unchanged object metrics."""

import copy
import csv
import hashlib
import json
import sys
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import numpy as np
import yaml
from hydra_python.datasets.artifacts import load_result, validate_result
from hydra_python.datasets.tasks import task_id
from hydra_python.evaluation.config import IoUAssociation
from hydra_python.evaluation.objects import graph_objects, match_objects, object_scores

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from evaluate import _objects


def _verify(task):
    directory = ROOT / "results" / task["task_id"]
    assert task_id(task) == task["task_id"]
    validate_result(directory)
    graph = load_result(directory)
    predicted = graph_objects(graph)
    visibility = json.loads((directory / "visible_objects.json").read_text())
    reference = [obj for obj in _objects(task) if visibility.get(str(obj.id), 0) >= 3]
    matches = match_objects(predicted, reference, IoUAssociation(threshold=0.25))
    if (
        task["provenance"]["variant"].endswith(("-improved", "-larger-model"))
        or task["provenance"]["variant"] == "merge-030"
    ):
        stages = json.loads((directory / "detection_stages.json").read_text())[
            "objects"
        ]
        matched = {reference[j].id for _, j in matches.pairs}
        failures = Counter()
        details = []
        for obj in reference:
            if obj.id in matched:
                continue

            stage = stages.get(str(obj.id), {})
            evidence = stage.get("filter_surviving_frames", 0)
            reason = (
                "no_correct_mask_evidence"
                if evidence == 0
                else "few_correct_evidence_frames"
                if evidence <= 5
                else "enough_evidence_but_no_3d_match"
            )
            failures[reason] += 1
            details.append(
                {
                    "id": obj.id,
                    "label": obj.label,
                    "diagnostic": reason,
                    "correct_evidence_frames": evidence,
                }
            )

        (directory / "failure_analysis.json").write_text(
            json.dumps(
                {
                    "definition": "Coverage diagnostic, not an exhaustive causal decomposition. Evidence uses >=25% pixel coverage and >=100 visible target pixels; its visibility criterion differs from evaluation. Six evidence frames do not guarantee consecutive association, valid geometry or correct extent.",
                    "counts": failures,
                    "unmatched_references": details,
                },
                indent=2,
            )
            + "\n"
        )

    actual = asdict(object_scores(predicted, reference, matches))
    study = json.loads((directory / "study_metrics.json").read_text())
    expected = study["objects"]["aabb"]["0.25"]["visible"]
    for key in ("matched", "predicted", "reference", "precision", "recall", "f1"):
        assert np.isclose(actual[key], expected[key]), (task["task_id"], key)

    for room in graph.get_layer("ROOMS").nodes:
        children = [
            graph.get_node(node).attributes.position[2] for node in room.children()
        ]
        if children:
            assert max(children) - min(children) <= 0.75001

    return {
        "variant": study["variant"],
        "scene": study["scene"],
        "split": study["split"],
        "frames": study["frames"],
        "task_id": task["task_id"],
        **actual,
    }


def main():
    """Recompute matching from native graphs and export a readable study report."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    rows = [_verify(task) for task in tasks]
    with (ROOT / "results.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    selected = next(
        task for task in tasks if task["provenance"]["variant"] == "merge-030"
    )
    preset = copy.deepcopy(
        {"hydra": selected["hydra"], "semantics": selected["semantics"]}
    )
    preset["hydra"]["active_window"].pop("track_logger")
    (ROOT / "learned-3rscan.yaml").write_text(
        "# Experimental: requires PerceptionReader/PerceptionPredictor in this directory.\n# Native-resolution inference and pose-based rotation are benchmark adapter options.\n"
        + yaml.safe_dump(preset, sort_keys=False)
    )
    by_name = {row["variant"]: row for row in rows}
    lines = [
        "# Learned 3RScan object debugging",
        "",
        "The target F1 >= 0.5 was reached on the debugging recording (0.522), but remains unmet on the three transfer recordings.",
        "The original validation recording has now been used for tuning and is no longer an independent validation result.",
        "",
        "Scores use category-aware, one-to-one 3D AABB matching at IoU 0.25, with the same canonical labels and reference populations throughout.",
        "Visible references have at least three observations under the existing evaluator.",
        "Native annotated mesh projection uses nearest vertices within 7.5 cm; these are approximate projected annotations.",
        "No annotation masks, object identities or reference boxes are supplied to learned inference or learned tracking.",
        "",
        "| Recording | Original | Tuned 26m | 26x | Annotation diagnostic |",
        "|---|---:|---:|---:|---:|",
    ]
    roles = [
        ("debug", "control", "merge-030"),
        ("other-pilot", "other-pilot-control", "other-pilot-improved"),
        ("living-space", "living-space-control", "living-space-improved"),
        (
            "furnished-workspace",
            "furnished-workspace-control",
            "furnished-workspace-improved",
        ),
    ]
    for role, control, improved in roles:
        names = [control, improved, role + "-larger-model", role + "-oracle"]
        lines.append(
            "| "
            + role
            + " | "
            + " | ".join(f"{by_name[name]['f1']:.3f}" for name in names)
            + " |"
        )

    lines.extend(
        [
            "",
            "The 26m settings were frozen before the three transfer scores were computed (see frozen_selection.json).",
            "The two newly selected scenes are disjoint reference/rescan groups and were chosen without model scores (validation_selection.json).",
            "Subsequent capacity and association comparisons are exploratory, not a new independent validation claim.",
            "Annotation runs use annotation instance identity and measure reconstructability, not learned performance or a strict learned upper bound.",
            "",
            "## Effective changes",
            "",
            "Use native-resolution RGB for inference, gravity-upright rotation from poses, inverse mask rotation into the fusion camera, concrete object prompts, and confidence-priority mask overlap.",
            "Replace fragile exact-voxel association with bounding-box association; confirm objects across multiple frames and retain geometry voxels observed twice.",
            "Reduce backend overmerging (same-category IoU 0.3, cross-category 1.0).",
            "The debugging result is 12 matches / 24 predictions / 22 visible references (precision 0.500, recall 0.545).",
            "The experimental preset disables track logging; its native-resolution and pose-based preprocessing require this directory's adapter, rather than the unmodified dataset runner.",
            "Multi-surface traversability places and the 0.75 m region height-span limit remain enabled.",
            "",
            "## Reproducibility and verification",
            "",
            "Hydra commit 366e8e81 exposes rotation and overlap options; semantic_inference commit 7d1bc17 implements confidence-priority overlap without changing detection IDs or defaults.",
            "The public-api-reproduction run checks all newly inferred masks against cached experimental masks and reproduces F1 0.522 exactly.",
            "The dependency-aware colcon build completed; focused Python tests passed (9 passed, 4 GPU variants skipped), with both new regressions rerun successfully.",
            f"All {len(rows)} tasks passed artifact validation and independent matching recomputation from saved native graphs; region child height spans were checked.",
            "The prior 45-run followup diagnostics were refreshed after correcting a graph lifetime error in auxiliary centroid comparisons; primary box-IoU scores were unaffected.",
            "",
            "Run with the existing environment: `bash profiling/graph-tuning-20261214/env.sh profiling/learned-objects-20261215/run.py`.",
            "Rebuild results: `bash profiling/graph-tuning-20261214/env.sh profiling/learned-objects-20261215/report.py`.",
            "See [all scores](results.csv), [RGB/depth/annotation alignment](alignment.png), [stage diagnostics](perception_probe.json), and the immutable task manifest (tasks.jsonl).",
            "Each results/<task_id> directory includes task.json, result.json, study_metrics.json, detection_stages.json, frontend/track_bindings.json and backend/dsg.sparkdsg.",
            "Task provenance records source commits; model_download.json records the official 26x checkpoint URL and SHA-256.",
            "",
            "## Association comparisons",
            "",
            "| Variant | F1 | TP | Predictions | References |",
            "|---|---:|---:|---:|---:|",
        ]
    )
    for row in rows:
        if row["split"] == "association-debug":
            lines.append(
                f"| {row['variant']} | {row['f1']:.3f} | {row['matched']} | {row['predicted']} | {row['reference']} |"
            )

    lines.extend(
        [
            "",
            "## Remaining misses and next work",
            "",
            "For the frozen 26m transfer runs, the 67 unmatched visible references break down as follows under the diagnostic pixel-coverage criterion:",
            "",
            "| Recording | No correct mask evidence | 1–5 correct evidence frames | >=6 evidence frames but no 3D match |",
            "|---|---:|---:|---:|",
        ]
    )
    for role, _, improved in roles[1:]:
        row = by_name[improved]
        counts = json.loads(
            (ROOT / "results" / row["task_id"] / "failure_analysis.json").read_text()
        )["counts"]
        lines.append(
            "| "
            + role
            + " | "
            + " | ".join(
                str(counts.get(key, 0))
                for key in (
                    "no_correct_mask_evidence",
                    "few_correct_evidence_frames",
                    "enough_evidence_but_no_3d_match",
                )
            )
            + " |"
        )

    lines.extend(
        [
            "",
            "This diagnostic is not a strict causal decomposition: its pixel-support visibility test differs from the evaluator, and repeated correct mask coverage does not guarantee track continuity or full-object geometry.",
            "The 26m transfer totals are 24 targets without correct mask evidence, 20 with limited evidence, and 23 with sufficient repeated evidence but failed 3D matching.",
            "Further progress needs both improved category/mask recall and association that preserves neighboring identities across partial views.",
            "Next, evaluate a mask model adapted using disjoint training scans, and investigate appearance-aware association on crowded furniture sequences; preserve the current metric and reserve new scene groups for the final test.",
            "Neither model training nor an appearance-tracker implementation is included in these results.",
            "A larger checkpoint and stricter IoU alone did not solve these losses.",
        ]
    )

    (ROOT / "REPORT.md").write_text("\n".join(lines) + "\n")
    verification = {
        "tasks_verified": len(rows),
        "metric": "category-aware one-to-one 3D AABB IoU 0.25",
        "manifest_sha256": hashlib.sha256(
            (ROOT / "tasks.jsonl").read_bytes()
        ).hexdigest(),
    }
    (ROOT / "verification.json").write_text(json.dumps(verification, indent=2) + "\n")
    print("ALL_CHECKS_PASSED", len(rows))


if __name__ == "__main__":
    main()
