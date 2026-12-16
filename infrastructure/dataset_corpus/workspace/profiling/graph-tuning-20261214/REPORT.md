# Four-dataset scene-graph pilot

Completed 84/84 comparisons.

All runs use the persistent multi-surface traversability estimator and native recorded or frozen Habitat poses.
Annotations and YOLOE have equal weight; annotation inputs use persistent instance identities, while YOLOE tracks instances geometrically.


## Scenes

| Dataset | Scene | Split | Levels |
| --- | --- | --- | ---: |
| mp3d | 1LXtFkjw3qL | tuning | 3 |
| hm3d | 00843-DYehNKdT76V | tuning | 2 |
| scannet | scene0069_00 | tuning | 2 |
| 3rscan | 5630cfd8-12bf-2860-8773-e3dde9da2aff | tuning | 1 |
| mp3d | 17DRP5sb8fy | validation | 1 |
| hm3d | 00862-LT9Jq6dN3Ea | validation | 3 |
| scannet | scene0000_00 | validation | 1 |
| 3rscan | 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | validation | 1 |

The two 3RScan scenes are single-floor controls.
A floor-height audit of the 50 annotated 3RScan recordings with the largest camera-height spans found no confirmed multi-floor example.

## Final presets on validation scenes

These scenes did not select the parameters.
The final multi-floor Habitat runs add downward stair views, so their before/after changes include improved input coverage.

| Dataset | Input | Object F1@.25 | Floor coverage | Region F1 |
| --- | --- | ---: | ---: | ---: |
| 3rscan | annotations | 0.952 → 0.952 | 0.325 → 0.339 | unavailable |
| 3rscan | yoloe | 0.062 → 0.000 | 0.325 → 0.339 | unavailable |
| hm3d | annotations | 0.727 → 0.822 | 0.712 → 0.744 | 0.385 → 0.360 |
| hm3d | yoloe | 0.186 → 0.156 | 0.715 → 0.741 | 0.357 → 0.343 |
| mp3d | annotations | 0.816 → 0.856 | 0.873 → 0.868 | 0.668 → 0.721 |
| mp3d | yoloe | 0.175 → 0.160 | 0.878 → 0.864 | 0.640 → 0.654 |
| scannet | annotations | 0.468 → 0.981 | 0.890 → 0.894 | unavailable |
| scannet | yoloe | 0.259 → 0.306 | 0.890 → 0.894 | unavailable |

## Final graphs and settings

- 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/f34d22dff94f7f0dbff116effcec74eeb13900a4dc7619fe508cdb19af931fa4/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-3rscan-annotations.yaml)
- 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/87acf217e84883f0084d593fa2805177df003b3cc6d47299d5de88ea10c4118b/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-3rscan-yoloe.yaml)
- 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/c0c94ffe0b834e75bf78723ef16f4d3fccab6ff404e448cb62caca732ff0742a/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-3rscan-annotations.yaml)
- 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/c51ecb8cd511582a09e12e3aa8f8bf8d8480b303b721a30bcd99e671633a39fa/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-3rscan-yoloe.yaml)
- hm3d / 00843-DYehNKdT76V / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/3555539919fa1b2e3b0d904f43f443a4d5d7c511992e11edaf75f8f325f68b7b/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-hm3d-annotations.yaml)
- hm3d / 00843-DYehNKdT76V / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/bb9b30cee390318e96416bbba38e370a94d52c1cb0da925735de4f61a2755ec9/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-hm3d-yoloe.yaml)
- hm3d / 00862-LT9Jq6dN3Ea / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/5aec52d72a34a8d87c7f2de45ee3b5ff0849a033bcd06e1fbabd4246e644b9e2/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-hm3d-annotations.yaml)
- hm3d / 00862-LT9Jq6dN3Ea / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/6068880b963f0e70afa546272442867bf3026d7a4de834d98e5c7128f3e1e0bf/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-hm3d-yoloe.yaml)
- mp3d / 17DRP5sb8fy / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/4e55b76af366c7a57a6e86430efd46694445aa40510cba864580515aee12b32a/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-mp3d-annotations.yaml)
- mp3d / 17DRP5sb8fy / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/be35aa3b172cc41cd335028147f52cc3a3c863724084ab8c2df9b2aaa6e1ee73/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-mp3d-yoloe.yaml)
- mp3d / 1LXtFkjw3qL / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/2c212e9035dd874304dcdcce7f6bf9645580ab46d00d705b8bb0cab1952eebad/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-mp3d-annotations.yaml)
- mp3d / 1LXtFkjw3qL / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/faa265f4740188b78c058204a19feff140fcadc1d2ea1b9b11012291848cd4b5/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-mp3d-yoloe.yaml)
- scannet / scene0000_00 / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/f60c3d58363892887f9076e5659a004d8731a9d96a0b0cdfbd1add765495445d/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-scannet-annotations.yaml)
- scannet / scene0000_00 / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/a1d6d2991a8be74705c37183d6097dfacc64cc8ef1ec4f477dc24dc198a603a9/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-scannet-yoloe.yaml)
- scannet / scene0069_00 / annotations: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/3ff9ee2b582973ada5370f5544c8f404e1170d7b43283c465aaebd4f465c6deb/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-scannet-annotations.yaml)
- scannet / scene0069_00 / yoloe: [graph](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/results/8bcc5101d7d6eaf16697345497a4259fc5e26eb90bdd05dc2b2d0069dd32ee1b/backend/dsg.sparkdsg), [settings](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/tuned-scannet-yoloe.yaml)

Per-floor object and place overlays:
- [00843-DYehNKdT76V](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/00843-DYehNKdT76V.png)
- [00862-LT9Jq6dN3Ea](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/00862-LT9Jq6dN3Ea.png)
- [00d42bed-778d-2ac6-86a7-0e0e5f5f5660](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/00d42bed-778d-2ac6-86a7-0e0e5f5f5660.png)
- [17DRP5sb8fy](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/17DRP5sb8fy.png)
- [1LXtFkjw3qL](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/1LXtFkjw3qL.png)
- [5630cfd8-12bf-2860-8773-e3dde9da2aff](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/5630cfd8-12bf-2860-8773-e3dde9da2aff.png)
- [scene0000_00](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/scene0000_00.png)
- [scene0069_00](/home/ubuntu/colcon_ws/profiling/graph-tuning-20261214/plots/scene0069_00.png)

All 16 final graphs have assigned regions and satisfy the configured 0.75 m cluster-height limit; maximum measured span is 0.749123 m.
This geometric bound does not guarantee a complete navigation path between floors.
The complete CSV and per-run JSON retain physically supported edge and floor-connectivity scores; these remain a limitation on the large MP3D pilot.
## Results

| Dataset / scene | Input | Settings | Object F1@.25 | Floor coverage | Floor precision | Region F1 |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | baseline | 0.769 | 0.777 | 0.525 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | connectivity | 0.769 | 0.814 | 0.429 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | coverage | 0.769 | 0.661 | 0.499 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | geometry | 0.950 | 0.777 | 0.525 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | multifloor | 0.950 | 0.813 | 0.423 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | annotations | precision | 0.789 | 0.558 | 0.486 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | yoloe | baseline | 0.061 | 0.777 | 0.525 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | yoloe | coverage | 0.100 | 0.661 | 0.499 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | yoloe | geometry | 0.067 | 0.777 | 0.525 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | yoloe | multifloor | 0.143 | 0.813 | 0.423 | unavailable |
| 3rscan / 5630cfd8-12bf-2860-8773-e3dde9da2aff | yoloe | precision | 0.143 | 0.558 | 0.486 | unavailable |
| hm3d / 00843-DYehNKdT76V | annotations | baseline | 0.693 | 0.807 | 0.854 | 0.507 |
| hm3d / 00843-DYehNKdT76V | annotations | connectivity | 0.693 | 0.830 | 0.835 | 0.489 |
| hm3d / 00843-DYehNKdT76V | annotations | coverage | 0.656 | 0.778 | 0.904 | 0.436 |
| hm3d / 00843-DYehNKdT76V | annotations | geometry | 0.797 | 0.803 | 0.859 | 0.427 |
| hm3d / 00843-DYehNKdT76V | annotations | multifloor | 0.797 | 0.809 | 0.833 | 0.494 |
| hm3d / 00843-DYehNKdT76V | annotations | precision | 0.740 | 0.762 | 0.921 | 0.420 |
| hm3d / 00843-DYehNKdT76V | yoloe | baseline | 0.182 | 0.808 | 0.856 | 0.507 |
| hm3d / 00843-DYehNKdT76V | yoloe | coverage | 0.142 | 0.778 | 0.900 | 0.434 |
| hm3d / 00843-DYehNKdT76V | yoloe | geometry | 0.205 | 0.805 | 0.866 | 0.435 |
| hm3d / 00843-DYehNKdT76V | yoloe | multifloor | 0.171 | 0.811 | 0.840 | 0.470 |
| hm3d / 00843-DYehNKdT76V | yoloe | precision | 0.184 | 0.760 | 0.922 | 0.422 |
| mp3d / 1LXtFkjw3qL | annotations | baseline | 0.832 | 0.736 | 0.810 | 0.655 |
| mp3d / 1LXtFkjw3qL | annotations | connectivity | 0.832 | 0.778 | 0.775 | 0.659 |
| mp3d / 1LXtFkjw3qL | annotations | coverage | 0.822 | 0.714 | 0.854 | 0.348 |
| mp3d / 1LXtFkjw3qL | annotations | geometry | 0.788 | 0.736 | 0.819 | 0.646 |
| mp3d / 1LXtFkjw3qL | annotations | multifloor | 0.793 | 0.763 | 0.784 | 0.684 |
| mp3d / 1LXtFkjw3qL | annotations | precision | 0.839 | 0.701 | 0.875 | 0.379 |
| mp3d / 1LXtFkjw3qL | yoloe | baseline | 0.159 | 0.730 | 0.810 | 0.663 |
| mp3d / 1LXtFkjw3qL | yoloe | coverage | 0.148 | 0.713 | 0.856 | 0.362 |
| mp3d / 1LXtFkjw3qL | yoloe | geometry | 0.206 | 0.746 | 0.810 | 0.657 |
| mp3d / 1LXtFkjw3qL | yoloe | multifloor | 0.137 | 0.767 | 0.782 | 0.685 |
| mp3d / 1LXtFkjw3qL | yoloe | precision | 0.153 | 0.696 | 0.879 | 0.382 |
| scannet / scene0069_00 | annotations | baseline | 0.000 | 0.851 | 0.814 | unavailable |
| scannet / scene0069_00 | annotations | connectivity | 0.000 | 0.878 | 0.794 | unavailable |
| scannet / scene0069_00 | annotations | coverage | 0.000 | 0.778 | 0.917 | unavailable |
| scannet / scene0069_00 | annotations | geometry | 1.000 | 0.851 | 0.814 | unavailable |
| scannet / scene0069_00 | annotations | multifloor | 1.000 | 0.852 | 0.789 | unavailable |
| scannet / scene0069_00 | annotations | precision | 0.000 | 0.736 | 0.926 | unavailable |
| scannet / scene0069_00 | yoloe | baseline | 0.133 | 0.851 | 0.814 | unavailable |
| scannet / scene0069_00 | yoloe | coverage | 0.125 | 0.778 | 0.917 | unavailable |
| scannet / scene0069_00 | yoloe | geometry | 0.143 | 0.851 | 0.814 | unavailable |
| scannet / scene0069_00 | yoloe | multifloor | 0.154 | 0.852 | 0.789 | unavailable |
| scannet / scene0069_00 | yoloe | precision | 0.154 | 0.736 | 0.926 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | annotations | baseline | 0.952 | 0.325 | 0.466 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | annotations | coverage | 0.952 | 0.245 | 0.580 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | annotations | geometry | 0.952 | 0.325 | 0.466 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | annotations | multifloor | 0.952 | 0.339 | 0.453 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | annotations | precision | 0.952 | 0.170 | 0.744 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | yoloe | baseline | 0.062 | 0.325 | 0.466 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | yoloe | coverage | 0.045 | 0.245 | 0.580 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | yoloe | geometry | 0.194 | 0.325 | 0.466 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | yoloe | multifloor | 0.000 | 0.339 | 0.453 | unavailable |
| 3rscan / 00d42bed-778d-2ac6-86a7-0e0e5f5f5660 | yoloe | precision | 0.000 | 0.170 | 0.744 | unavailable |
| hm3d / 00862-LT9Jq6dN3Ea | annotations | baseline | 0.727 | 0.712 | 0.897 | 0.385 |
| hm3d / 00862-LT9Jq6dN3Ea | annotations | coverage | 0.704 | 0.693 | 0.958 | 0.360 |
| hm3d / 00862-LT9Jq6dN3Ea | annotations | geometry | 0.828 | 0.707 | 0.902 | 0.328 |
| hm3d / 00862-LT9Jq6dN3Ea | annotations | multifloor | 0.822 | 0.744 | 0.819 | 0.360 |
| hm3d / 00862-LT9Jq6dN3Ea | annotations | precision | 0.725 | 0.697 | 0.974 | 0.286 |
| hm3d / 00862-LT9Jq6dN3Ea | yoloe | baseline | 0.186 | 0.715 | 0.895 | 0.357 |
| hm3d / 00862-LT9Jq6dN3Ea | yoloe | coverage | 0.190 | 0.688 | 0.956 | 0.371 |
| hm3d / 00862-LT9Jq6dN3Ea | yoloe | geometry | 0.212 | 0.707 | 0.900 | 0.408 |
| hm3d / 00862-LT9Jq6dN3Ea | yoloe | multifloor | 0.156 | 0.741 | 0.826 | 0.343 |
| hm3d / 00862-LT9Jq6dN3Ea | yoloe | precision | 0.158 | 0.698 | 0.973 | 0.308 |
| mp3d / 17DRP5sb8fy | annotations | baseline | 0.816 | 0.873 | 0.698 | 0.668 |
| mp3d / 17DRP5sb8fy | annotations | coverage | 0.820 | 0.849 | 0.837 | 0.305 |
| mp3d / 17DRP5sb8fy | annotations | geometry | 0.861 | 0.880 | 0.708 | 0.653 |
| mp3d / 17DRP5sb8fy | annotations | multifloor | 0.856 | 0.868 | 0.671 | 0.721 |
| mp3d / 17DRP5sb8fy | annotations | precision | 0.821 | 0.864 | 0.928 | 0.541 |
| mp3d / 17DRP5sb8fy | yoloe | baseline | 0.175 | 0.878 | 0.703 | 0.640 |
| mp3d / 17DRP5sb8fy | yoloe | coverage | 0.176 | 0.843 | 0.838 | 0.298 |
| mp3d / 17DRP5sb8fy | yoloe | geometry | 0.193 | 0.883 | 0.733 | 0.645 |
| mp3d / 17DRP5sb8fy | yoloe | multifloor | 0.160 | 0.864 | 0.657 | 0.654 |
| mp3d / 17DRP5sb8fy | yoloe | precision | 0.172 | 0.866 | 0.931 | 0.301 |
| scannet / scene0000_00 | annotations | baseline | 0.468 | 0.890 | 0.668 | unavailable |
| scannet / scene0000_00 | annotations | coverage | 0.468 | 0.788 | 0.820 | unavailable |
| scannet / scene0000_00 | annotations | geometry | 0.981 | 0.890 | 0.668 | unavailable |
| scannet / scene0000_00 | annotations | multifloor | 0.981 | 0.894 | 0.620 | unavailable |
| scannet / scene0000_00 | annotations | precision | 0.468 | 0.736 | 0.863 | unavailable |
| scannet / scene0000_00 | yoloe | baseline | 0.259 | 0.890 | 0.668 | unavailable |
| scannet / scene0000_00 | yoloe | coverage | 0.276 | 0.788 | 0.820 | unavailable |
| scannet / scene0000_00 | yoloe | geometry | 0.374 | 0.890 | 0.668 | unavailable |
| scannet / scene0000_00 | yoloe | multifloor | 0.306 | 0.894 | 0.620 | unavailable |
| scannet / scene0000_00 | yoloe | precision | 0.306 | 0.736 | 0.863 | unavailable |

## Interpretation and scoring scope

- Object scores use category-aware one-to-one box matches; duplicate predictions reduce precision. Visible objects require at least 100 annotated pixels in three frames.
- Floor coverage uses full navigation geometry for Habitat scenes and native annotated floor/stair surfaces for recordings, at 20 cm vertical tolerance. Footprint precision checks sampled predicted footprints against floor geometry within 20 cm; observed coverage is also retained in results.csv.
- MP3D and HM3D use navigation meshes for places. MP3D uses house annotations for rooms and objects. HM3D room footprints come from the full semantic mesh, with room categories from existing metadata; object bounds come from the native semantic mesh instances.
- 3RScan labels are transferred from native annotated vertices to registered depth points within 7.5 cm. These are approximate projected annotations. The selected scans have one annotated floor; vertical camera travel does not imply a second floor.
- ScanNet and 3RScan lack independently annotated room partitions in this study; region counts and assignment coverage are reported, while region accuracy remains unavailable.
- Tuning and validation scenes are separate. These eight scenes are a pilot, not a full-dataset benchmark.
- Final object settings are selected separately for annotation and YOLOE inputs. Annotation geometry improves strongly; YOLOE category errors and missed objects remain a major limitation.
- Centroid F1 at 0.5 m and object-surface precision/recall at 5 cm are retained in results.csv. The primary object table uses category-aware IoU of 0.25.

## Reproduce

Generation revisions are frozen in tasks.jsonl: initial comparisons use Hydra 0a4fb9a9; final graphs use 816af198. Region evaluation uses the floor-assignment correction in f441a6e1.
To regenerate a frozen task, build its generation revisions with colcon, then run record_build.py to record that build before starting workers. Reuse completed graphs when evaluating at a newer metric revision.
Run `bash profiling/graph-tuning-20261214/env.sh profiling/graph-tuning-20261214/run.py` from the workspace root.
Each result directory contains task.json, pipeline.json, backend/dsg.sparkdsg, backend/mesh.ply, image_store, observations, and native and study metrics.
Refresh room evaluation with rescore_regions.py, then run report.py --plots to rebuild the tables and figures.
Validation: 330 Hydra tests (two skipped), 82 Khronos tests, and 22 Python evaluation tests passed. The new height-span test and the overlapping-floor regression both ran.

The experiment scripts and manifests are under profiling/graph-tuning-20261214.
