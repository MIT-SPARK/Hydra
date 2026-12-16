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

### Four-dataset profiles

Use the complete profiles in [config/dataset_runs](../hydra/config/dataset_runs) for MP3D, HM3D, ScanNet and 3RScan:

```bash
hydra dataset plan src/hydra/hydra/config/dataset_runs/scannet-learned.yaml --output tasks.jsonl
hydra dataset run tasks.jsonl --index 0 --output /results --scratch /local/scratch
hydra dataset backend /results/FRONTEND_TASK_ID --output /backend-results
```

Each dataset has `DATASET-annotations.yaml` and `DATASET-learned.yaml` profiles.
They specify this workspace's `/mnt/mirrors` data, local model weights and two example scene IDs; edit these paths and selections for another installation.
These profiles disable the online backend with `hydra.backend: {type: ''}` and save frontend graphs and meshes.
The top-level `backend` section configures one later pass of graph updates, including object merging and region clustering.
The frontend run saves this section with resolved region-query embeddings in `backend_config.json`, so the later pass does not load the image encoder or rerender the scene.
`hydra dataset backend` writes a separate result and preserves its frontend input.
This pass applies graph update functors once; it does not replay pose-graph factors, optimize trajectories, or deform the mesh.
Use an online backend when those operations are required.
The Habitat profiles reference saved stair-view trajectories at `profiling/stair-connectivity-20261215/{scene_id}.stair-sweep.txt`; supply a trajectory for every selected scene.
The HM3D stage definition describes the mirror's uncompressed Z-up meshes rather than the distribution's Basis assets.

All profiles use the same 10 cm background map, 30 cm multi-surface place regions, 9 cm region height variation, and 0.75 m region-cluster height-span limit.
Both input queues hold at most five packets, frontend packet collation is disabled, and active-window pushes wait for frontend queue capacity.
Khronos emits updates at one-second intervals in dataset time; disabling collation retains these updates, rather than emitting an update for every RGB-D frame.
The place clearance radius is zero: this represents support topology and does not certify clearance for a robot body.
The slope limit 3 permits diagonal support rises of about 42 cm at this map resolution; validate graph paths for the intended robot.

Annotation profiles use persistent annotation instance IDs, three-frame track confirmation and one-observation geometry voxels.
Learned profiles use YOLOE-26m with concrete object prompts, upright inference, confidence-priority mask overlap, bounding-box association, five-frame track confirmation and two-observation geometry support.
Learned object F1 of 0.5 has not been established across these datasets.
ScanNet retains its NYU40 labelspace and raw-category remapping; the other profiles share the MP3D vocabulary.
These semantic differences do not change the traversability place settings.

## Processing rate

The runner submits frames as fast as Hydra can accept them and runs Hydra's
modules in parallel. Configure these settings to control sampling and updates:

| Setting | Effect |
| --- | --- |
| `datasets[].options.stride` | Use every Nth recorded frame; default 1. |
| `datasets[].options.max_frames` | Stop after this many usable input frames. |
| `hydra.default_num_threads` | Default component workers and OpenCV pool size; defaults to the Slurm CPU allocation or 4. |
| `hydra.active_window.max_input_queue_size` | Input queue capacity; default 5. Submission waits when full; 0 removes the limit. |
| `hydra.frontend.max_input_queue_size` | Pending active-window output capacity; 0 is unbounded. The active window waits when full. |
| `hydra.frontend.no_packet_collation` | Set true to process every active-window output separately. |
| `hydra.active_window.full_update_separation_s` | Reconstruction output interval in dataset seconds. |
| `hydra.frontend.keyframe_selector` | Select which frontend outputs to retain as keyframes. |

Frontend and backend updates follow the active window's configured output rate;
they need not run for every input frame. Pending work finishes before saving.
For ScanNet, `options.fps` replaces recorded timestamps with frame-index timing;
set it when the recording has no timestamps.
Set `hydra.save_raw_timing: true` to retain the update samples used by `hydra_python.evaluation.timing.processing_rates`.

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
Set `labelspace.invalid_labels: []` to reconstruct geometry where predictions are unknown.
Keeping 0 invalid also masks those depth measurements.

For sideways camera images, set `rotation_type` on the semantics entry, for example `ROTATE_90_CLOCKWISE` for a 90-degree clockwise inference rotation.
Predictions are returned on the original camera pixel grid before depth fusion.
Set `mask_overlap_policy: confidence` on that entry to give the highest-confidence detection each overlapping pixel while retaining its instance ID.
The defaults are no rotation and detection-order overlap handling.
Set `upright: true` on the semantics entry to choose a quarter-turn inference rotation from each optical camera pose in a Z-up world.
Keep `rotation_type` unset when using pose-based upright inference.
The runner restores category and instance images to the depth camera's pixel grid before fusion.
The supplied learned profiles retain native color resolution rather than subsampling with `image_stride`.

### 3RScan mesh annotations

Set `datasets[].options.annotation_source: mesh` to project the native 3RScan mesh categories and instance IDs onto registered depth.
Provide `category_mapping` from native category names to the run's labelspace; `annotation_tolerance_m` defaults to 0.075 m.
This requires `trimesh`, `scipy`, `labels.instances.annotated.v2.ply`, `mesh.refined.0.010000.segs.v2.json` and `semseg.v2.json` beside the sequence.
Depth points without a nearby annotated vertex remain unknown.
These approximate projected annotations measure reconstruction with supplied instance identities; learned profiles do not read the mesh annotations.
Alternatively, supply color-aligned `options.labels` and `options.instances` directories containing `<frame-id>.png` files.

## ScanNet instance annotations

Read native annotation ZIPs alongside the sensor stream without unpacking them:

```yaml
options:
  labels: '/datasets/ScanNet/scans/{scene_id}/{scene_id}_2d-label-filt.zip'
  instances: '/datasets/ScanNet/scans/{scene_id}/{scene_id}_2d-instance-filt.zip'
  fps: 30
  stride: 3
  image_stride: 2
```

`image_stride` samples color, labels, and instances on the same pixel grid and scales the camera intrinsics accordingly; depth is registered to that camera.
Annotation paths also accept directories containing frame-indexed PNGs.
ScanNet label PNGs contain raw ScanNet category IDs; use `semantics[].mapping` to map them to the run's labelspace.
Instance IDs stay unchanged.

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
For seeded trajectories, `return_to_start: true` reserves distance and frame budget for a return leg.

### Annotation geometry

Semantic masks come from Habitat's semantic mesh, which can differ from the textured scene in geometry and occlusion.
The default `depth_source: rendered` uses the textured scene's depth.
For geometry-oracle experiments, set `options: {depth_source: semantic}` to use depth from the semantic mesh instead.

To discard conflicting annotations while retaining textured RGB and depth, set `options: {annotation_depth_tolerance_m: 0.05}`.
Pixels whose semantic-mesh depth differs by more than 5 cm are marked unknown in the labels and instance masks.
The default tolerance of zero disables filtering; a positive tolerance requires rendered depth.
Both evaluation reports record the depth source and annotation tolerance.

## Khronos

Set `hydra.paths: [khronos]` and `hydra.active_window.type: ActiveWindow`.
Use `hydra.active_window.min_output_separation` for its output interval in seconds.

### Multi-floor places

Use persistent support surfaces to retain places on vertically overlapping floors.
For a camera 1.5 m above its support surface, configure the frontend as follows:

```yaml
frontend:
  traversability_places:
    type: traversability
    layer: PLACES
    estimator: {type: MultiSurfaceTraversabilityEstimator, clearance_m: 1.2}
    clustering:
      type: RegionGrowingTraversabilityClustering
      max_radius: 0.8
      support_height_below_body_m: 1.5
```

Set `support_height_below_body_m` for the body poses supplied by your reader.
Clustering also grows from previously reachable support when new neighboring surfaces become observable, including after the camera moves to another floor.
Each multi-surface place uses a support cell as its center and traces each footprint direction to its first exit from the assigned cells.
For reproducible offline comparisons, set `frontend.no_packet_collation: true` to process every map update and its robot pose.

Use `estimator.clearance_start_m` to keep body clearance checks above adjacent stair risers when changing map resolution.
Clearance checks begin at the larger of this height and two map voxels above support.

For open-vocabulary regions, limit the world-Z span of an agglomerative cluster to prevent connected stairs from joining rooms on different floors:

```yaml
backend:
  update_functors:
    regions:
      clustering: {max_height_span_m: 0.75}
```

This setting requires `AgglomerativeIBClustering`; omit it to leave cluster heights unconstrained.
Place edges between floors remain available for navigation.

## Evaluation settings

Evaluation commands display a terminal summary and save the full JSON report.
Add `--json` to print the full report to stdout for scripts.
Install Hydra's `evaluation` extra for reference geometry and trajectory evaluation.
Use the `plot` extra for optional figures; terminal summaries need no plotting dependencies.

Configure observations before planning tasks:

```yaml
evaluation:
  floor_labels: [2, 16]
  object_bounds: true
  object_stride: 4
  object_surface_resolution: 0.02
  object_association: {method: iou, threshold: 0.1}
```

Evaluation settings are validated during planning and before pipeline startup.
Unknown settings and invalid values are errors.
Omit `evaluation` or set it to `null` to disable observation recording; `{}` enables recording with defaults.
Bounds and surface recording default to disabled, the pixel stride defaults to 4, and floor labels default to an empty list.

## MP3D evaluation

For an MP3D run recorded with the settings below, evaluate the result in the Habitat environment with Hydra's `evaluation` extra installed:

```bash
hydra dataset evaluate-mp3d /results/TASK_ID
```

The evaluator writes `metrics.json` and `evaluation_samples.npz` into the result directory.
It reports navigation coverage, room partitions and categories, object box overlap, and floor connectivity.
Coverage, room, and object scores include both scene-wide results and results restricted to observed annotations.

### Prepare the run

Before planning tasks, configure the observations and region queries needed for evaluation:

```yaml
embeddings:
  model_name: /weights/siglip2-base-patch16-224
  device: cuda
  prompt_template: 'a photo of a {name}.'
  region_prompts: [bathroom, bedroom, kitchen, living room, hallway, stairwell]
evaluation: {floor_labels: [2, 16]}
```

`floor_labels` selects annotated categories produced by the Habitat reader's `category_mapping`.
The example uses floor and stair labels from `ade20k_mp3d`.
Observations retain the annotated surfaces and object visibility needed to score runs that use learned predictions.
Image features and region queries use the same local model snapshot; prompt order assigns region label IDs starting at 1.

For Khronos instance tracking and open-vocabulary regions, load `hydra/config/datasets/mp3d_open_regions.yaml` in the run's `hydra` settings and use the `ade20k_mp3d` labelspace.
Its object filter excludes structural categories, so update that filter when changing taxonomies.
Plan and run the tasks using the [commands above](#configure-and-run), then evaluate the resulting directory.

## Region evaluation

Evaluate regions from a saved HM3D or MP3D run:

```bash
hydra dataset evaluate-regions /results/TASK_ID
```

For HM3D, configure the prepared room annotations before planning the run:

```yaml
evaluation:
  regions:
    reference: '/datasets/hm3dsem_walks/val/{scene_id}/scene_info.json'
```

Save per-floor region plots:

```python
from hydra_python.evaluation.region_results import plot_region_result

plot_region_result('/results/TASK_ID')
```

## Object evaluation

For a saved ScanNet or MP3D run, compare extracted objects with instance annotations:

```bash
hydra dataset evaluate-objects /results/TASK_ID
```

Install Hydra's `evaluation` extra to read ScanNet reference meshes.
This command uses the same object scores as `evaluate-mp3d`, with additional per-object and annotation-bound diagnostics.
The evaluator writes `object_metrics.json` with axis-aligned box scores for all reference objects and for objects seen in at least three frames with at least 100 valid pixels per frame.
Per-object diagnostics report the best overlap with any category, the best overlap with the correct category, and the predicted-to-reference extent ratio along each world axis.
Diagnostic candidates may repeat across references; precision, recall, and F1 use one-to-one matches.

Both reports contain the same `objects` section, with detection scores under `all` and `visible`.
The default association requires matching categories and IoU of at least 0.10.
For position-based association, set `evaluation.object_association: {method: centroid, threshold: 0.5}`; the threshold is in meters.
Graph centroids use node positions, and reference centroids use annotation box centers.
Both strategies match one-to-one and maximize the number of valid associations before optimizing overlap or distance.
Precision, recall, and F1 measure object presence; mean IoU and localization error describe the associated geometry separately.
Mean IoU is `null` when no pairs match, and recall and F1 are `null` when no reference objects exist.
`objects.aabb` additionally reports scores at IoU thresholds of 0.05, 0.10, 0.25, and 0.50, plus the configured IoU threshold.

For ScanNet, reference boxes come from mesh instances in the native sensor trajectory frame and use NYU40 category IDs.
Configure the run's labelspace and semantic mapping to use those IDs.
Use `options.category_file` to override the default `scannetv2-labels.combined.tsv` in the ScanNet dataset root.

To also compare reconstructed objects against the annotated surfaces seen during the run, enable these observations before planning tasks:

```yaml
evaluation: {object_bounds: true, object_stride: 4}
```

`object_stride` samples the annotation images on every fourth row and column in this example.
The resulting `observed_objects.json` records world-frame bounds separately for each annotated instance.
The evaluator expands these bounds to voxel edges using the tracker's `voxel_size`, or 0.1 m when no tracker voxel size is configured.
These bounds use unfiltered depth extrema, so depth and annotation outliers can enlarge them.

### Surface precision and recall

To also record visible annotated surfaces, set `evaluation.object_surface_resolution: 0.02` before planning tasks.
`evaluation.object_stride` controls pixel sampling for both bounds and surfaces.
The run stores deduplicated 2 cm cells per annotated instance in `object_surfaces.npz`.
Instance identities are preserved independently of the image label vocabulary.

`evaluate-objects` reports nearest-point precision and recall at 5 cm and 10 cm using the same associations as object F1.
`objects.surfaces.matched_macro` averages scores over associations with recorded reference surfaces, and `scored_matches` gives their count.
These means are `null` when no associations can be scored.
`objects.surfaces.macro` also includes missed objects and missing reference surfaces with zero scores.
References without recorded surfaces are listed separately in the report.
Khronos triangle meshes are sampled uniformly over area; point clouds use retained vertices.
Hydra objects use their associated scene-mesh vertices in world coordinates.
These scores compare observed depth surfaces, while object F1 uses the full annotation boxes.

## Trajectory evaluation

Compare saved agent poses with a reference trajectory:

```bash
hydra dataset evaluate-trajectory /results/TASK_ID --reference trajectory.csv
hydra dataset evaluate-trajectory /results/TASK_ID --reference trajectory.csv --agent b --alignment origin --json
```

The CSV has a header followed by `timestamp_ns,x,y,z,qw,qx,qy,qz` rows, with positions in meters and body-to-world orientations.
The header names are ignored, and additional columns such as velocity and bias are allowed.
The default agent partition is `a`.
Evaluation associates timestamps within 0.01 seconds and aligns with a rigid SE(3) transform without scale correction.
Use `--max-time-diff-s` to change the timestamp tolerance, `--alignment origin` to align the first matched poses, or `--alignment none` when both trajectories already share a frame.
SE(3) alignment requires enough non-collinear matched positions to determine a rigid transform.

`trajectory_metrics.json` contains the alignment transform, matched reference timestamps, per-pose translation and rotation errors, and their RMSE in meters and degrees.
Evaluation does not modify either trajectory or the saved graph.
To align a graph explicitly, clone it and call `transform` with the returned `reference_T_prediction` matrix.

## Results

Results are saved under `/results/TASK_ID`, containing the graph, mesh, `image_store/`, logs, timing summaries, `task.json`, and `result.json`.
Frontend-only results contain `frontend/dsg.sparkdsg` and `frontend/mesh.ply`; online and deferred backend results contain `backend/dsg.sparkdsg` and `backend/mesh.ply`.
`result.json` identifies the saved `graph_stage`, and `load_result` loads that stage.
Deferred backend results preserve the original generation timings as `frontend_timing/` and `frontend_timing_stats.csv`, with backend pass timings in `timing/` and `timing_stats.csv`.
A repeated run validates and skips an existing completed result.
Failed generation runs retain their scratch directory and print its path.

```python
from hydra_python.datasets.artifacts import load_result
from hydra_python.image_store import ImageStore

graph = load_result('/results/TASK_ID')
with ImageStore.open('/results/TASK_ID') as images:
    frames = list(images.frames())
```
