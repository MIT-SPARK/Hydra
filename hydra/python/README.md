### Installation

0. Build Hydra normally via colcon and make sure your colcon workspace is sourced

> **Note**<br>
> You can also manually build and install every listed dependency of Hydra (and Hydra) instead of building through colcon, but we do not maintain instructions on how to do this. Proceed at your own risk!

1. Make a virtual environment (you can use `venv` or whatever you want):

```bash
mkdir /path/to/environment
cd /path/to/environment
python3 -m virtualenv -p /usr/bin/python3 --download hydra # or some other environment name
```

2. Install the python package (n.b., this installs a non-editable version):

```bash
source /path/to/hydra/environment/bin/activate

# note that you may want to install a different version of spark_dsg than is installed automatically by the bindings
pip install /path/to/colcon_ws/src/spark_dsg
pip install /path/to/colcon_ws/src/hydra/hydra
```

Without a Hydra build (CMake cannot find `hydra`), `pip install` installs only the pure-python parts and `import hydra_python` warns that the bindings are not built.

Install `hydra_python[plot]` to use timing and MP3D coverage plots.

### Run configuration and output

Python uses the same `config_utilities` arguments for configuration as the ROS node:

```python
import hydra_python as hydra

hydra.init_config_context([
    "hydra",
    "--config-utilities-file", "dataset.yaml",
    "--config-utilities-file", "labels.yaml@labelspace",
    "--config-utilities-yaml", "{robot_id: 0, log_path: /tmp/hydra-run}",
])
context = hydra.RunContext()
pipeline = hydra.HydraPipeline(sensor, context, max_queue_size=5)
pipeline.start()
# pipeline.step(timestamp_ns, odom_R_body_wxyz, odom_t_body, rgb, depth, labels)
pipeline.stop()  # drain pending work; stop(force=True) discards remaining work
pipeline.save()
```

After `start()`, `step()` returns whether the input was queued and blocks while
the bounded input queue is full. Image buffers are copied before submission.
Without `start()`, `step()` processes the input synchronously.

To supply an optional instance mask or frame feature with a pose matrix:

```python
pipeline.step(
    timestamp_ns, world_T_body, rgb, depth, labels,
    instances=instance_mask,
    feature=image_embedding,
)
```

> :warning:**Warning**<br>
> Instance masks must be single-channel integer arrays with 8-, 16-, or 32-bit elements and IDs in `[-32768, 32767]`.
> Unrepresentable IDs raise `ValueError`.

For a labelspace generated from a segmentation model, populate a `Labelspace` and pass it when constructing the context:

```python
labels = hydra.Labelspace()
labels.label_names = {0: "unknown", 1: "floor", 2: "chair"}  # Use the model's IDs and names.
labels.total_labels = max(labels.label_names) + 1
labels.invalid_labels = {0}
labels.object_labels = {2}
labels.surface_places_labels = {1}
context = hydra.RunContext(labelspace=labels)
pipeline = hydra.HydraPipeline(sensor, context)
```

Each `init_config_context()` replaces the previous parsing context.
Construct a new context and pipeline for a dataset with different settings or a different labelspace.

> :warning:**Warning**<br>
> Only one pipeline can execute at a time in a process.

`RunSettings` holds process defaults such as verbosity, thread counts, and timing options.
Constructing a pipeline restores the defaults captured by its context.
Robot IDs and coordinate frames live in `RobotConfig`, and labelspaces and output paths belong to each `RunContext`.

Configure each module's `save_graph_mode` and `save_mesh_mode` to control its graph and mesh exports, see more info [here](../../output_files.md).

Calling `save()` on the pipeline uses the default output directory.
`save(output)` overrides the destination for saved scene graphs (but will not move any runtime artifacts to the overriden directory).
Configure `frontend.keyframe_selector` with `{type: KeyframeSelector, log_keyframes: true}` to write accepted keyframes to `<log_path>/frontend/keyframes` during processing.
Set `block_on_full_queue: true` in this configuration to wait for disk writers instead of dropping keyframes when the queue is full.

Set `log_to_file: true` to retain `hydra.log` in the output directory.
`log_max_bytes` bounds each log file and `log_max_files` controls the number of rotated backups.

### Input adapters

For unaligned depth or distorted color, use the camera adapters described in the
[sensor guide](../../doc/setting_up_a_new_sensor.md#unaligned-or-distorted-images).
Place their `adapters` list at the top level of the Python pipeline configuration.
To preprocess images before inference, call `adapter.apply(camera, ...)` and use
`np.asarray(result["depth"])` or `np.asarray(result["color"])` to read the result.

### Image store

`hydra_python.image_store` indexes the image logs Hydra and Khronos write (keyframe archives, track logs) into an image store and reads it back; it does not need the compiled bindings.
See [its README](src/hydra_python/image_store/README.md) and `hydra image-store --help`.

### Dataset processing

Use `hydra dataset` to run recorded scenes or Habitat trajectories and save graphs,
meshes, and keyframes. See the [dataset runner guide](../../doc/dataset_runner.md).

### HM3D room benchmark

The [HM3D room benchmark](../eval/README.md) compares region clustering methods using
HOV-SG trajectories and annotations.

### Running on MP3D Image Dataset

Point Hydra at the scene(s) you want to run:
```
hydra run mp3d /data/datasets/1LXtFkjw3qL [other scenes...]
```

This commmand runs against a dataset structured like this
```
.
├── camera_info.yaml
├── color
│   ├── rgb_0000000.png
│   ├── rgb_0000001.png
│   ├── rgb_0000002.png
│   ├── rgb_0000003.png
│   ├── rgb_0000004.png
│   ├── rgb_0000005.png
│   ├── rgb_0000006.png
│   ├── rgb_0000007.png
│   ├── rgb_0000008.png
│   └── rgb_0000009.png
├── depth
│   ├── depth_0000000.tiff
│   ├── depth_0000001.tiff
│   ├── depth_0000002.tiff
│   ├── depth_0000003.tiff
│   ├── depth_0000004.tiff
│   ├── depth_0000005.tiff
│   ├── depth_0000006.tiff
│   ├── depth_0000007.tiff
│   ├── depth_0000008.tiff
│   └── depth_0000009.tiff
├── labels
│   ├── labels_0000000.png
│   ├── labels_0000001.png
│   ├── labels_0000002.png
│   ├── labels_0000003.png
│   ├── labels_0000004.png
│   ├── labels_0000005.png
│   ├── labels_0000006.png
│   ├── labels_0000007.png
│   ├── labels_0000008.png
│   └── labels_0000009.png
└── poses.csv
```
with `camera_info.yaml` as
```yaml
cx: 320.0
cy: 240.0
fx: 320.00000000000006
fy: 320.00000000000006
height: 480
width: 640
```
and `poses.csv` as
```
timestamp_ns,tx,ty,tz,qw,qx,qy,qz
0,3.663007259368897,-3.0140908559163413,0.680124095082283,-0.6739747339486684,0.6739747339486684,0.2139113320953844,-0.2139113320953844
200000000,3.5630072355270386,-2.8724242051442466,0.680124095082283,-0.6739747339486684,0.6739747339486684,0.2139113320953844,-0.2139113320953844
400000000,3.4630072116851807,-2.730757554372152,0.680124095082283,-0.6739747339486684,0.6739747339486684,0.2139113320953844,-0.2139113320953844
600000000,3.3630071878433228,-2.589090903600057,0.680124095082283,-0.6739747339486684,0.6739747339486684,0.2139113320953844,-0.2139113320953844
800000000,3.263007164001465,-2.4474242528279624,0.680124095082283,-0.6739747339486684,0.6739747339486684,0.2139113320953844,-0.2139113320953844
1000000000,3.263007164001465,-2.4474242528279624,0.680124095082283,-0.6314914426627815,0.6314914426627815,0.3181486411155627,-0.3181486411155627
1200000000,3.263007164001465,-2.4474242528279624,0.680124095082283,-0.5730058467300353,0.5730058467300353,0.4143239066397151,-0.4143239066397151
1400000000,3.263007164001465,-2.4474242528279624,0.680124095082283,-0.5000000000000001,0.5000000000000001,0.5,-0.5
1600000000,3.0741182963053384,-2.4474242528279624,0.680124095082283,-0.5000000000000001,0.5000000000000001,0.5,-0.5
1800000000,2.8852294286092124,-2.4474242528279624,0.680124095082283,-0.5000000000000001,0.5000000000000001,0.5,-0.5
```

### Setting up Habitat

Set up habitat via [conda](https://github.com/facebookresearch/habitat-sim#installation) first, and then pip install Hydra into that environment.

For direct simulator access, `HabitatInterface` accepts `dataset_config`, `width`,
`height`, `hfov`, and `gpu_device_id` as keyword arguments. Use `set_sensor_pose()`
to render an absolute camera pose in Habitat coordinates, and `close()` when done.
For dataset processing, see the [runner guide](../../doc/dataset_runner.md#habitat-trajectories).

**For Nathan:** Incus requires configuring EGL. Make the file `usr/share/glvnd/egl_vendor.d/10_nvidia.json` containing (see [here](https://github.com/facebookresearch/habitat-sim/issues/1671)):
```
{
    "file_format_version" : "1.0.0",
    "ICD" : {
        "library_path" : "libEGL_nvidia.so.0"
    }
}
```

### Timing

Inspect or plot timing from a saved run:

```bash
hydra timing show /path/to/results
hydra timing plot /path/to/results
hydra timing timeline /path/to/results
```

Timer names use `component/timer`, such as `frontend/spin` or `backend/update`.

For runs recorded with `save_raw_timing: true`, inspect processing times and dataset-time update rates:

```python
from hydra_python.evaluation.timing import processing_rates

rates = processing_rates('/results/TASK_ID')
```

### Evaluating saved scene graphs

Compare reference and predicted graph objects:

```python
from hydra_python.evaluation.config import CentroidAssociation
from hydra_python.evaluation.objects import graph_objects, match_objects, object_scores

predictions = graph_objects(predicted_graph)
reference = graph_objects(reference_graph)
matches = match_objects(predictions, reference, CentroidAssociation(threshold=0.25))
scores = object_scores(predictions, reference, matches)
print(scores.precision, scores.recall, scores.f1)
```

Objects match when their categories agree and their node centroids are within 0.25 meters.
Omit the association argument to use the default IoU threshold of 0.10.
Matching is one-to-one, so duplicate predictions count against precision.
For dataset-level navigation, room, and object metrics, see [MP3D evaluation](../../doc/dataset_runner.md#mp3d-evaluation).
For saved object and annotation-bound comparisons on ScanNet or MP3D, see [object evaluation](../../doc/dataset_runner.md#object-evaluation).

Room and place evaluators are available from `hydra_python.evaluation.native` as `RoomEvaluator` and `PlaceEvaluator`.
Construct these with `from_file`, then call `eval(graph)` to reuse their reference geometry across graphs.
For trajectory alignment and error, see [trajectory evaluation](../../doc/dataset_runner.md#trajectory-evaluation).
