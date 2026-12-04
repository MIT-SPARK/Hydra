# Dataset runner

Build the [runner image](../../docker/runner/README.md), or follow the Python
[installation instructions](README.md#installation).

## Run a scene

```bash
hydra dataset discover scannet /datasets/scannet/scans
hydra dataset plan run.yaml --output tasks.jsonl
hydra dataset run tasks.jsonl --index 0 --output /results --scratch /local/scratch
hydra dataset validate /results/TASK_ID
```

A run configuration selects datasets, Hydra settings, and a labelspace:

```yaml
datasets:
  - type: scannet
    root: /datasets/scannet/scans
    scenes: [scene0000_00]
    options: {labels: '/datasets/labels/{scene_id}', fps: 30, stride: 5, max_frames: 100}
hydra: [/configs/hydra/datasets/habitat.yaml]
labelspace:
  type: from_config
  total_semantic_labels: 3
  invalid_labels: [0]
  object_labels: [2]
  surface_places_labels: [1]
semantics: [{type: annotations, mapping: {1: 1, 5: 2}}]
```

Use the labelspace and annotation mapping for your dataset. Dataset entries can
also supply their own `hydra`, `labelspace` and `semantics` settings.
Hydra settings accept an inline mapping or an ordered list of YAML files. Set
`hydra.default_num_threads` for threads (default: Slurm CPU allocation or four) and
`hydra.frontend.keyframe_selector` for keyframe selection.

The worker runs Hydra's modules in parallel and submits input as fast as the
bounded input queue allows. `hydra.active_window.max_input_queue_size` sets its
capacity (default: five frames; zero disables the limit). Submission blocks when
it is full. The worker drains the pipeline before saving.

Configure the active window's output interval in Hydra: `full_update_separation_s`
for reconstruction or `min_output_separation` for Khronos. The worker preserves
these settings, so frontend/backend updates and retained keyframes can be less
frequent than input frames.

`stride` samples recorded frames; `max_frames` limits usable frames. ScanNet
recordings without timestamps need an explicit `fps`. Paths in a manifest must be
available at the same locations on the worker. Re-plan after changing settings.

## Input layouts

| Dataset type | Expected input |
| --- | --- |
| `scannet`, `scannet200` | Scene folders containing `.sens`; optional aligned labels in `options.labels/<frame-index>.png`. |
| `scannetpp` | Extracted iPhone depth in `iphone/depth` and `iphone/nerfstudio/transforms.json`, with RGB paths relative to the transforms file. |
| `3rscan` | Scene folders with `sequence.zip` or extracted `sequence/`; optional aligned semantic PNGs in `options.labels`. |
| `arkitscenes` | `lowres_depth`, `lowres_wide`, `lowres_wide_intrinsics`, `lowres_wide.traj`, and optional confidence maps. |
| `hm3d`, `mp3d` | Habitat meshes, navigation data, and `options.dataset_config` pointing to the scene-dataset JSON. |
| `prepared` | Scene folders containing the `scene.json` format below. |

Readers align depth and color to one pinhole camera using the
[native input adapters](../../doc/setting_up_a_new_sensor.md#unaligned-or-distorted-images).
External semantic PNGs must match their source color images; readers apply the
same color remapping to labels.

Prepared scenes use optical-camera-to-world poses, a gravity-aligned world with
Z up, and image paths relative to `scene.json`:

```json
{
  "camera": {"width": 640, "height": 480, "fx": 320, "fy": 320, "cx": 319.5, "cy": 239.5},
  "depth_scale": 0.001,
  "frames": [{"id": "0", "timestamp_ns": 1000000000,
              "world_T_camera": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]],
              "rgb": "rgb/0.jpg", "depth": "depth/0.png", "labels": "labels/0.png"}]
}
```

## YOLOE predictions

Use the inference image. Mount the weights directory at `/weights` read-only,
including `mobileclip2_b.ts` for the text encoder. For another mount location,
set `SEMANTIC_INFERENCE_MODEL_DIR` accordingly.

```yaml
semantics:
  - type: yoloe
    model:
      model_name: /weights/yoloe-26m-seg.pt
      text_prompt: [floor, wall, chair]
      confidence_threshold: 0.25
    label_ids: [1, 2, 3]
    device: cuda
```

The `model` fields are semantic_inference's YOLOE settings. Hydra uses its
`InstanceSegmenter` with tracking disabled and maps categories to `label_ids`;
zero remains unknown. Set the run's labelspace to contain those IDs.

## Habitat

Habitat planning needs the Habitat image and a GPU. Set
`options.trajectory: {type: seeded, seed: 42, fps: 5, max_frames: 100}` to generate
routes. Map Habitat categories with `options.category_mapping: {floor: 1, chair: 2}`.

Supplied trajectories use one flattened 4×4 sensor pose per line:
`options.trajectory: {type: supplied, poses: /poses/scene.txt, convention: world-optical}`.
Use `convention: habitat-camera` for Habitat axes, or `type: hovsg` for HOV-SG exports.

## Khronos

For Khronos, set `hydra.paths: [khronos]` and configure its active window under
`hydra.active_window` with `type: ActiveWindow`. Run one task per process.

## Results

A completed task contains `backend/dsg.sparkdsg`, `backend/mesh.ply`, `image_store/`,
Hydra logs and timing summaries, `task.json`, and `result.json`. The worker checks
the copied result before publishing it; rerunning a completed task validates and
skips it. Failed runs retain scratch data and print its path for debugging.

```python
from hydra_python.datasets.artifacts import load_result
from hydra_python.image_store import ImageStore

graph = load_result('/results/TASK_ID')
with ImageStore.open('/results/TASK_ID') as images:
    frames = list(images.frames())
```
