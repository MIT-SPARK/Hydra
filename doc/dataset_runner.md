# Running Hydra on datasets

Use `hydra dataset` to process scenes and save scene graphs, meshes, and RGB-D
keyframes. Build a [runner image](../docker/runner/README.md), or install the
[Python bindings](../hydra/python/README.md#installation).

## Configure and run

Save this as `run.yaml`, replacing the paths and scene ID for your dataset:

```yaml
datasets:
  - type: scannet
    root: /datasets/scannet/scans
    scenes: [scene0000_00]
    options: {labels: '/datasets/labels/{scene_id}', fps: 30, stride: 5}
hydra: [/path/to/hydra/hydra/config/datasets/habitat.yaml]
labelspace:
  type: from_config
  total_semantic_labels: 3
  invalid_labels: [0]
  object_labels: [2]
  surface_places_labels: [1]
semantics: [{type: annotations, mapping: {1: 1, 5: 2}}]
```

The example maps annotation IDs 1 and 5 to floor and chair; unmapped IDs become
unknown (0). Choose the mapping and labelspace for your annotations, or use
[YOLOE predictions](#yoloe-predictions).

```bash
hydra dataset discover scannet /datasets/scannet/scans
hydra dataset plan run.yaml --output tasks.jsonl
hydra dataset run tasks.jsonl --index 0 --output /results --scratch /local/scratch
hydra dataset validate /results/TASK_ID
```

`discover` lists available scenes. `plan` writes one task per scene and semantics
configuration to a new JSONL file. `run --index` selects a task by its zero-based
line number and prints its result directory. Run separate tasks in separate
processes to process multiple scenes concurrently.

Dataset entries can override `hydra`, `labelspace`, and `semantics`. Hydra settings
accept an inline mapping or a list of YAML files, merged in order. All dataset
and model paths must be accessible on the worker; for containers, see the
[mounting instructions](../docker/runner/README.md#run-with-podman).
Generate a new task file after changing settings.

## Processing rate

The runner submits frames as fast as Hydra can accept them and runs Hydra's
modules in parallel. Configure these settings to control sampling and updates:

| Setting | Effect |
| --- | --- |
| `datasets[].options.stride` | Use every Nth recorded frame; default 1. |
| `datasets[].options.max_frames` | Stop after this many usable input frames. |
| `hydra.default_num_threads` | Default component workers and OpenCV pool size; defaults to the Slurm CPU allocation or 4. |
| `hydra.active_window.max_input_queue_size` | Input queue capacity; default 5. Submission waits when full; 0 removes the limit. |
| `hydra.active_window.full_update_separation_s` | Reconstruction output interval in dataset seconds. |
| `hydra.frontend.keyframe_selector` | Select which frontend outputs to retain as keyframes. |

Frontend and backend updates follow the active window's configured output rate;
they need not run for every input frame. Pending work finishes before saving.
For ScanNet, `options.fps` replaces recorded timestamps with frame-index timing;
set it when the recording has no timestamps.

## Input formats

| Dataset type | Expected input |
| --- | --- |
| `scannet`, `scannet200` | Scene folders containing `.sens`; optional semantic PNGs at `options.labels/<frame-index>.png`. |
| `scannetpp` | Extracted iPhone depth in `iphone/depth` and `iphone/nerfstudio/transforms.json`, with RGB paths relative to the transforms file. |
| `3rscan` | Scene folders with `sequence.zip` or extracted `sequence/`; optional semantic PNGs in `options.labels`. |
| `arkitscenes` | `lowres_depth`, `lowres_wide`, `lowres_wide_intrinsics`, `lowres_wide.traj`, and optional confidence maps. |
| `hm3d`, `mp3d` | Habitat meshes, navigation data, and `options.dataset_config` pointing to the scene-dataset JSON. |
| `prepared` | Scene folders containing `scene.json`, as below. |

Readers align depth and color using the
[input adapters](setting_up_a_new_sensor.md#unaligned-or-distorted-images).
External semantic PNGs must match their source color images; readers apply the
same color remapping to labels.

For already aligned RGB-D data, use `prepared` with image paths relative to
`scene.json`, depth scaled to meters by `depth_scale`, and optical-camera-to-world
poses in a gravity-aligned, Z-up world:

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

Use the inference image and mount the model weights at `/weights`, including
`mobileclip2_b.ts`. For another location, set `SEMANTIC_INFERENCE_MODEL_DIR`.
Replace the run's `semantics` section with:

```yaml
semantics:
  - type: yoloe
    model:
      model_name: /weights/yoloe-26m-seg.pt
      text_prompt: [floor, chair]
      confidence_threshold: 0.25
    label_ids: [1, 2]
    device: cuda
```

Each prompt maps to the corresponding `label_ids` entry in the run's labelspace;
0 is unknown. The `model` fields use semantic_inference's YOLOE settings.

## Habitat trajectories

Use the Habitat image and a GPU for both planning and running. Add these dataset
options to generate a route and map semantic categories to your labelspace:

```yaml
options:
  dataset_config: /datasets/habitat/scene_dataset_config.json
  category_mapping: {floor: 1, chair: 2}
  trajectory: {type: seeded, seed: 42, fps: 5, max_frames: 100}
```

For supplied poses, use
`trajectory: {type: supplied, poses: /poses/scene.txt, convention: world-optical}`.
The pose file contains one flattened 4×4 sensor pose per line. Use
`convention: habitat-camera` for Habitat axes, or `type: hovsg` for HOV-SG exports.

## Khronos

Set `hydra.paths: [khronos]` and `hydra.active_window.type: ActiveWindow`.
Use `hydra.active_window.min_output_separation` for its output interval in seconds.

## MP3D instances and open-vocabulary regions

Use `hydra/config/datasets/mp3d_open_regions.yaml` with the `ade20k_mp3d` labelspace as a starting point for Khronos instance tracking and multi-floor places.
Its detector excludes structural categories and unknown instances; adapt that filter when changing taxonomies.
For learned masks, set `labelspace.invalid_labels: []` to retain geometry where the model predicts unknown label 0.
Keeping 0 invalid masks those depth measurements from reconstruction as well.

Supply `embeddings` alongside the run's `semantics` configuration:

```yaml
embeddings:
  model_name: /weights/siglip2-base-patch16-224
  device: cuda
  prompt_template: 'a photo of a {name}.'
  region_prompts: [bathroom, bedroom, kitchen, living room, hallway, stairwell]
evaluation: {floor_labels: [2, 16]}
```

Image and text embeddings use the same local SigLIP snapshot.
Region prompt order determines region label IDs, starting at 1.
Templates add text context without changing region names or label order.
Calibrate the region clustering `score_threshold` when changing embedding models; the MP3D configuration uses SigLIP2 cosine similarities.
The optional evaluation records use annotations only for scoring visibility and observed floor area; they do not supply predictions to Hydra.

For 10 Hz imagery at 1 m/s, use `trajectory: {type: seeded, seed: 42, fps: 10, step_m: 0.1, max_distance_m: 300, max_frames: 4000, return_to_start: true}`.
Returning to the start reserves route budget for the final leg.
`active_window.min_output_separation: 0.2` limits frontend and backend updates while reconstruction and tracking consume every submitted frame.
Rates refer to dataset time; the batch runner processes without wall-clock pacing.
Enable `hydra.save_raw_timing: true` to verify the actual rates with `hydra_python.evaluation.processing_rates`.

The existing `traversability` frontend supports overlapping floors through `MultiSurfaceTraversabilityEstimator` and height-aware `RegionGrowingTraversabilityClustering`.
The clustering setting `support_height_below_body_m` must match the supplied poses: the Habitat reader uses camera poses, so set it to 1.5 m.
The estimator owns clearance settings; clustering owns step, slope, seed, and region-height limits.
Set `estimator.clearance_m` and `estimator.clearance_radius_m` to the required agent height and radius; a zero radius checks only a vertical column.
Only surfaces reached from observed support near the trajectory enter the graph; archived places persist across floor changes.
Use region-growing clustering for this estimator; block clustering supports a single surface only.

## Results

Results are saved under `/results/TASK_ID`, containing `backend/dsg.sparkdsg`,
`backend/mesh.ply`, `image_store/`, logs, timing summaries, `task.json`, and
`result.json`. A repeated run validates and skips an existing completed result.
Failed runs retain their scratch directory and print its path.

```python
from hydra_python.datasets.artifacts import load_result
from hydra_python.image_store import ImageStore

graph = load_result('/results/TASK_ID')
with ImageStore.open('/results/TASK_ID') as images:
    frames = list(images.frames())
```
