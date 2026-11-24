# HM3D room evaluation

This evaluation adapts the eight-scene HM3D-SEM room benchmark from
[HOV-SG — Hierarchical Open-Vocabulary 3D Scene Graphs for Language-Grounded Robot Navigation (RSS 2024)](https://arxiv.org/abs/2403.17846),
also used in [FOUND-IT, Section IV-C (2026)](https://arxiv.org/html/2605.25371v1#S4.SS3).
The dataset is [Habitat-Matterport 3D Semantics (CVPR 2023)](https://arxiv.org/abs/2210.05633).
HOV-SG supplies the camera trajectories, manual room categories, and floor bounds.

Hydra reconstructs GVD or region-growing traversability places from those views.
VMF and agglomerative IB receive the same graph and PE-Core-L14-336 features.
Results include projected room precision/recall, generated labels, coverage, and
CPU clustering time. Scoring uses `RoomMetrics` through `hydra_python.evaluation.native`.

## Run

Build Hydra with `HYDRA_BUILD_EVALUATION=ON` and Python bindings, then source the
workspace. Have headless Habitat-Sim 0.3.3 and a CUDA Perception Encoder environment
available. Get the HM3DSem v0.2 validation assets using the
[HOV-SG data instructions](https://github.com/hovsg/HOV-SG#habitat-matterport-3d-semantics).
Use [HOV-SG d6e65a5](https://github.com/hovsg/HOV-SG/tree/d6e65a53c8be6faec3f01f00d1644d967f89e605)
and place [Perception Encoder 3e352cc](https://github.com/facebookresearch/perception_models/tree/3e352cca660658d4b5c90f42a7808b11469e4c66)
next to it as `perception_models`.

Copy [`hm3d/benchmark.yaml`](hm3d/benchmark.yaml), edit its paths and cases, and run
from the workspace root. `habitat-python` and `encoder-python` below denote the
interpreters for those environments; each needs NumPy, SciPy, Pillow, and PyYAML.

```bash
EVAL=src/hydra/hydra/eval/hm3d
CONFIG=path/to/benchmark.yaml
export ROS_LOG_DIR="$PWD/log/ros"
mkdir -p "$ROS_LOG_DIR"
habitat-python "$EVAL/prepare.py" render "$CONFIG"
python3 "$EVAL/prepare.py" reconstruct "$CONFIG"
encoder-python "$EVAL/prepare.py" encode "$CONFIG"
python3 "$EVAL/prepare.py" ground_truth "$CONFIG"
python3 "$EVAL/prepare.py" export "$CONFIG"
python3 "$EVAL/benchmark.py" "$CONFIG"
```

Outputs are written under the configured `output`: frozen inputs in `inputs/`,
and metrics, case definitions, hashes, and per-scene CSV in `comparison/`.
Optional YAML sweeps select settings on the other seven scenes. Use `--scene <id>`
for a single-scene run. For traversability, set `places: traversability`,
`camera_height_m: 1.5`, and a separate output directory; retain `observations` to
reuse renders. Stop preparation before collecting final timing measurements.
