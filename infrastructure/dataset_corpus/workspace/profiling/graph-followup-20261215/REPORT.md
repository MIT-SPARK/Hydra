# Object recall and stair follow-up

Completed 45/45 new comparisons.

The sweep uses the four original tuning scenes. Selected changes are subsequently checked on the original validation scenes; these results do not establish generalization beyond the small pilot.
Camera poses, images, category prompts, object geometry, and region settings are held fixed within each object scene.
The main sweep changes min_num_observations and min_voxel_hits together; a focused follow-up changes observation count while retaining five voxel hits.


## Validation of training-selected changes

Selection uses tuning F1 only. Changed settings are checked on the original validation scenes; these are the same validation scenes used in the pilot, not newly sampled scenes.
A changed setting is recommended only when validation F1 improves and recall does not decrease. The sample remains one validation scene per dataset.

| Dataset | Confidence | Observations / hits | Validation precision | Validation recall | Validation F1 | Decision |
| --- | ---: | --- | ---: | ---: | ---: | --- |
| mp3d | 0.10 | 5 / 5 | 0.255 → 0.214 | 0.117 → 0.146 | 0.160 → 0.173 | Use changed settings |
| hm3d | 0.25 | 3 / 3 | 0.325 → 0.301 | 0.102 → 0.139 | 0.156 → 0.190 | Use changed settings |
| scannet | 0.25 | 5 / 5 | 0.244 | 0.407 | 0.306 | Retain control; sweep did not improve tuning F1 |
| 3rscan | 0.25 | 5 / 5 | 0.000 | 0.000 | 0.000 | Retain control; sweep did not improve tuning F1 |

Recommended object presets contain both the Hydra configuration and the corresponding semantic inference settings.
Retained controls indicate that this sweep did not establish a better setting; they do not establish acceptable learned accuracy. The unchanged 3RScan validation control still has zero object F1.

- [mp3d preset](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/recommended-object-mp3d.yaml)
- [hm3d preset](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/recommended-object-hm3d.yaml)
- [scannet preset](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/recommended-object-scannet.yaml)
- [3rscan preset](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/recommended-object-3rscan.yaml)

- [mp3d tested validation graph](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results/8d1992e21344cb4f3fae1ca72dcef3b90c7efa4f7dcf1202804bf444f0953759/backend/dsg.sparkdsg)
- [hm3d tested validation graph](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results/2bd678ea0ff4dd124463d0e742abd3fc6228fd56ee8fb378ffdd7716ec5bc912/backend/dsg.sparkdsg)


## Object confidence and confirmation sweep

Each aggregate weights the four datasets equally. F1 uses category-aware one-to-one 3D IoU ≥0.25.

| Confidence | Confirmation | Scenes | Precision | Recall | F1 | Duplicate rate |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.25 | 5 | 4 | 0.244 | 0.203 | 0.151 | 0.006 |
| 0.25 | 3 | 4 | 0.164 | 0.202 | 0.132 | 0.007 |
| 0.25 | 2 | 4 | 0.140 | 0.215 | 0.134 | 0.005 |
| 0.15 | 5 | 4 | 0.171 | 0.205 | 0.136 | 0.000 |
| 0.15 | 3 | 4 | 0.106 | 0.195 | 0.109 | 0.002 |
| 0.15 | 2 | 4 | 0.086 | 0.195 | 0.096 | 0.002 |
| 0.10 | 5 | 4 | 0.120 | 0.189 | 0.109 | 0.000 |
| 0.10 | 3 | 4 | 0.114 | 0.219 | 0.124 | 0.002 |
| 0.10 | 2 | 4 | 0.085 | 0.212 | 0.101 | 0.001 |

Best complete tuning configuration: confidence 0.25, confirmation 5; mean F1 0.151.

[Object sweep plot](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/object_sweep.png).

Category-agnostic one-to-one IoU and centroid scores are retained in results.csv and association_diagnostics.json. They measure localization with category constraints removed; they are not the primary accuracy score.

## Observation confirmation with fixed voxel support

Confidence remains 0.25 and voxel hits remain five. Only min_num_observations changes from five to three.

| Dataset | Observations | Voxel hits | Precision | Recall | F1 |
| --- | ---: | ---: | ---: | ---: | ---: |
| mp3d | 5 | 5 | 0.357 | 0.085 | 0.137 |
| mp3d | 3 | 5 | 0.258 | 0.096 | 0.140 |
| hm3d | 5 | 5 | 0.243 | 0.132 | 0.171 |
| hm3d | 3 | 5 | 0.173 | 0.132 | 0.150 |
| scannet | 5 | 5 | 0.091 | 0.500 | 0.154 |
| scannet | 3 | 5 | 0.071 | 0.500 | 0.125 |
| 3rscan | 5 | 5 | 0.286 | 0.095 | 0.143 |
| 3rscan | 3 | 5 | 0.071 | 0.048 | 0.057 |

## Detection-stage evidence

A mask provides evidence when one predicted instance covers at least 25% of the valid annotated target pixels in a frame; the target must have at least 100 pixels.
The table counts visible reference objects with evidence in at least one frame. The ≥5-frame column counts correct-category evidence surviving basic filtering in five or more frames; this is an upper bound on confirmation opportunities, not an observed native track count.
A generous pixel-coverage diagnostic does not imply a correct mask or a stable track.
The filtering approximation includes depth range, excluded categories, and minimum point count. Native outlier, volume, tracking, and extraction losses remain combined downstream.

| Dataset | Confidence | Visible GT | Any-category mask | Correct-category mask | After basic filters | ≥5 frames | Final 3D matches | Category-agnostic 3D matches |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| mp3d | 0.25 | 177 | 127 | 63 | 63 | 39 | 15 | 27 |
| mp3d | 0.15 | 177 | 151 | 82 | 82 | 51 | 22 | 41 |
| mp3d | 0.10 | 177 | 158 | 94 | 94 | 65 | 30 | 52 |
| hm3d | 0.25 | 68 | 52 | 33 | 33 | 22 | 9 | 11 |
| hm3d | 0.15 | 68 | 53 | 40 | 40 | 30 | 10 | 13 |
| hm3d | 0.10 | 68 | 53 | 40 | 40 | 36 | 6 | 8 |
| scannet | 0.25 | 2 | 2 | 2 | 2 | 1 | 1 | 1 |
| scannet | 0.15 | 2 | 2 | 2 | 2 | 1 | 1 | 1 |
| scannet | 0.10 | 2 | 2 | 2 | 2 | 1 | 1 | 1 |
| 3rscan | 0.25 | 21 | 18 | 8 | 8 | 5 | 2 | 4 |
| 3rscan | 0.15 | 21 | 19 | 9 | 9 | 5 | 1 | 5 |
| 3rscan | 0.10 | 21 | 20 | 12 | 12 | 6 | 0 | 2 |

## Stair resolution comparison

Annotation inputs use identical frozen poses, including the existing downward stair views. Only reconstruction voxel size changes from 0.10 to 0.05 m; truncation stays at 0.30 m.
An edge is supported only when every sample along its straight segment has navigation-mesh support within 0.20 m vertically. Samples are spaced at most 0.10 m apart.
This support check does not establish full robot-body clearance. The voxel-size comparison also changes estimator sampling while keeping its meter-valued settings fixed.

| Scene | Phase | Voxels | Unsupported edges | Supported floor pairs | Floor coverage | Region F1 | Graph |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 1LXtFkjw3qL | tuning | 0.10 m | 0.518 | 1/3 | 0.763 | 0.684 | [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/2c212e9035dd874304dcdcce7f6bf9645580ab46d00d705b8bb0cab1952eebad/backend/dsg.sparkdsg) |
| 1LXtFkjw3qL | tuning | 0.05 m | 0.519 | 0/3 | 0.740 | 0.622 | [graph](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results/74af139d7fb015e2b30de18dc072eb3b9042654892a97004dec6dece145093a7/backend/dsg.sparkdsg) |
| 00843-DYehNKdT76V | tuning | 0.10 m | 0.499 | 0/1 | 0.809 | 0.494 | [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/3555539919fa1b2e3b0d904f43f443a4d5d7c511992e11edaf75f8f325f68b7b/backend/dsg.sparkdsg) |
| 00843-DYehNKdT76V | tuning | 0.05 m | 0.490 | 1/1 | 0.807 | 0.510 | [graph](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results/e4d3101983e73132079034e90d014d265d2b1ac01891d3c523653a79a13096db/backend/dsg.sparkdsg) |
| 00862-LT9Jq6dN3Ea | validation | 0.10 m | 0.440 | 0/3 | 0.744 | 0.360 | [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/5aec52d72a34a8d87c7f2de45ee3b5ff0849a033bcd06e1fbabd4246e644b9e2/backend/dsg.sparkdsg) |
| 00862-LT9Jq6dN3Ea | validation | 0.05 m | 0.381 | 1/3 | 0.695 | 0.248 | [graph](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results/10dec360040e3e1b85d48548d33d0c2adf12f59dda115ad902ee9f0968279ce9/backend/dsg.sparkdsg) |

### 1LXtFkjw3qL

- [Stair side view 0](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/1LXtFkjw3qL-stair-0.png)
- [Stair side view 1](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/1LXtFkjw3qL-stair-1.png)
- [Stair side view 2](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/1LXtFkjw3qL-stair-2.png)


| Stair area | Voxels | Reconstructed stair samples | Place-covered stair samples | Unsupported local edges |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 0.10 m | 0.913 | 0.823 | 136/326 |
| 0 | 0.05 m | 0.926 | 0.817 | 203/408 |
| 1 | 0.10 m | 1.000 | 0.982 | 22/61 |
| 1 | 0.05 m | 1.000 | 1.000 | 24/71 |
| 2 | 0.10 m | 1.000 | 0.200 | 13/30 |
| 2 | 0.05 m | 1.000 | 0.644 | 17/37 |

Stair samples are navigation-mesh points more than 25 cm from a declared floor elevation, near height-changing route segments.
Reconstruction coverage uses nearest reconstructed vertices within 20 cm; place coverage uses native place footprints within 20 cm vertically. These local diagnostics do not assert a traversable path.

### 00843-DYehNKdT76V

- [Stair side view 0](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/00843-DYehNKdT76V-stair-0.png)


| Stair area | Voxels | Reconstructed stair samples | Place-covered stair samples | Unsupported local edges |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 0.10 m | 0.947 | 0.792 | 247/497 |
| 0 | 0.05 m | 0.958 | 0.830 | 271/566 |

Stair samples are navigation-mesh points more than 25 cm from a declared floor elevation, near height-changing route segments.
Reconstruction coverage uses nearest reconstructed vertices within 20 cm; place coverage uses native place footprints within 20 cm vertically. These local diagnostics do not assert a traversable path.

### 00862-LT9Jq6dN3Ea

- [Stair side view 0](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/00862-LT9Jq6dN3Ea-stair-0.png)


| Stair area | Voxels | Reconstructed stair samples | Place-covered stair samples | Unsupported local edges |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 0.10 m | 0.857 | 0.663 | 209/723 |
| 0 | 0.05 m | 0.873 | 0.594 | 314/916 |

Stair samples are navigation-mesh points more than 25 cm from a declared floor elevation, near height-changing route segments.
Reconstruction coverage uses nearest reconstructed vertices within 20 cm; place coverage uses native place footprints within 20 cm vertically. These local diagnostics do not assert a traversable path.

## Artifacts and reproduction

[Complete metrics](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/results.csv), [frozen tasks](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/tasks.jsonl), [artifact hashes](/home/ubuntu/colcon_ws/profiling/graph-followup-20261215/verification.json).
Native graphs and meshes, per-object frame evidence, full object metrics, and floor/region metrics are retained in each result directory.
Run from the workspace root using `bash profiling/graph-tuning-20261214/env.sh profiling/graph-followup-20261215/run.py`.
The optional secondary.py worker handles remaining tasks in reverse order; per-task locks prevent duplicate publication.
After generation, run stairs.py followed by report.py through the same environment script.
No production defaults are changed by this experiment. Native sources and installed libraries are the verified pilot build; no native code was changed.
