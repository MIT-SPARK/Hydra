# Learned 3RScan object debugging

The target F1 >= 0.5 was reached on the debugging recording (0.522), but remains unmet on the three transfer recordings.
The original validation recording has now been used for tuning and is no longer an independent validation result.

Scores use category-aware, one-to-one 3D AABB matching at IoU 0.25, with the same canonical labels and reference populations throughout.
Visible references have at least three observations under the existing evaluator.
Native annotated mesh projection uses nearest vertices within 7.5 cm; these are approximate projected annotations.
No annotation masks, object identities or reference boxes are supplied to learned inference or learned tracking.

| Recording | Original | Tuned 26m | 26x | Annotation diagnostic |
|---|---:|---:|---:|---:|
| debug | 0.000 | 0.522 | 0.488 | 1.000 |
| other-pilot | 0.143 | 0.216 | 0.211 | 0.976 |
| living-space | 0.000 | 0.281 | 0.321 | 0.904 |
| furnished-workspace | 0.067 | 0.255 | 0.348 | 0.920 |

The 26m settings were frozen before the three transfer scores were computed (see frozen_selection.json).
The two newly selected scenes are disjoint reference/rescan groups and were chosen without model scores (validation_selection.json).
Subsequent capacity and association comparisons are exploratory, not a new independent validation claim.
Annotation runs use annotation instance identity and measure reconstructability, not learned performance or a strict learned upper bound.

## Effective changes

Use native-resolution RGB for inference, gravity-upright rotation from poses, inverse mask rotation into the fusion camera, concrete object prompts, and confidence-priority mask overlap.
Replace fragile exact-voxel association with bounding-box association; confirm objects across multiple frames and retain geometry voxels observed twice.
Reduce backend overmerging (same-category IoU 0.3, cross-category 1.0).
The debugging result is 12 matches / 24 predictions / 22 visible references (precision 0.500, recall 0.545).
The experimental preset disables track logging; its native-resolution and pose-based preprocessing require this directory's adapter, rather than the unmodified dataset runner.
Multi-surface traversability places and the 0.75 m region height-span limit remain enabled.

## Reproducibility and verification

Hydra commit 366e8e81 exposes rotation and overlap options; semantic_inference commit 7d1bc17 implements confidence-priority overlap without changing detection IDs or defaults.
The public-api-reproduction run checks all newly inferred masks against cached experimental masks and reproduces F1 0.522 exactly.
The dependency-aware colcon build completed; focused Python tests passed (9 passed, 4 GPU variants skipped), with both new regressions rerun successfully.
All 63 tasks passed artifact validation and independent matching recomputation from saved native graphs; region child height spans were checked.
The prior 45-run followup diagnostics were refreshed after correcting a graph lifetime error in auxiliary centroid comparisons; primary box-IoU scores were unaffected.

Run with the existing environment: `bash profiling/graph-tuning-20261214/env.sh profiling/learned-objects-20261215/run.py`.
Rebuild results: `bash profiling/graph-tuning-20261214/env.sh profiling/learned-objects-20261215/report.py`.
See [all scores](results.csv), [RGB/depth/annotation alignment](alignment.png), [stage diagnostics](perception_probe.json), and the immutable task manifest (tasks.jsonl).
Each results/<task_id> directory includes task.json, result.json, study_metrics.json, detection_stages.json, frontend/track_bindings.json and backend/dsg.sparkdsg.
Task provenance records source commits; model_download.json records the official 26x checkpoint URL and SHA-256.

## Association comparisons

| Variant | F1 | TP | Predictions | References |
|---|---:|---:|---:|---:|
| debug-association-0.15 | 0.412 | 7 | 12 | 22 |
| debug-association-0.3 | 0.200 | 3 | 8 | 22 |
| other-pilot-association-0.15 | 0.200 | 4 | 19 | 21 |
| other-pilot-association-0.3 | 0.171 | 3 | 14 | 21 |
| living-space-association-0.15 | 0.196 | 5 | 12 | 39 |
| living-space-association-0.3 | 0.204 | 5 | 10 | 39 |
| furnished-workspace-association-0.15 | 0.417 | 10 | 23 | 25 |
| furnished-workspace-association-0.3 | 0.390 | 8 | 16 | 25 |

## Remaining misses and next work

For the frozen 26m transfer runs, the 67 unmatched visible references break down as follows under the diagnostic pixel-coverage criterion:

| Recording | No correct mask evidence | 1–5 correct evidence frames | >=6 evidence frames but no 3D match |
|---|---:|---:|---:|
| other-pilot | 8 | 3 | 6 |
| living-space | 12 | 11 | 8 |
| furnished-workspace | 4 | 6 | 9 |

This diagnostic is not a strict causal decomposition: its pixel-support visibility test differs from the evaluator, and repeated correct mask coverage does not guarantee track continuity or full-object geometry.
The 26m transfer totals are 24 targets without correct mask evidence, 20 with limited evidence, and 23 with sufficient repeated evidence but failed 3D matching.
Further progress needs both improved category/mask recall and association that preserves neighboring identities across partial views.
Next, evaluate a mask model adapted using disjoint training scans, and investigate appearance-aware association on crowded furniture sequences; preserve the current metric and reserve new scene groups for the final test.
Neither model training nor an appearance-tracker implementation is included in these results.
A larger checkpoint and stricter IoU alone did not solve these losses.
