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

Timing plots require `hydra_python[plot]`. Modules can be imported without the
plotting extras; plotting functions report the missing dependencies when called.
Trajectory CSV I/O uses NumPy and preserves integer nanosecond timestamps.
`Trajectory.dataframe()` has been removed; use `times` and `poses` for array access.

### Run configuration and output

Python uses the same `config_utilities` file merging, inline overrides, and
substitutions as the ROS node:

```python
import hydra_python as hydra

hydra.init_config_context([
    "hydra",
    "--config-utilities-file", "dataset.yaml",
    "--config-utilities-file", "labels.yaml@labelspace",
    "--config-utilities-yaml", "{robot_id: 0, log_path: /tmp/hydra-run}",
])
context = hydra.RunContext()
pipeline = hydra.HydraPipeline(sensor, context)
# pipeline.step(timestamp_ns, odom_R_body_wxyz, odom_t_body, rgb, depth, labels)
pipeline.stop()  # drain pending work; stop(force=True) discards remaining work
pipeline.save()
```

For a labelspace generated from a segmentation model, populate a `Labelspace`
and pass it when constructing the context:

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

This overrides the parsed labelspace and copies its values into the run. Later
changes to `labels` do not change the context. Other settings still come from
`config_utilities`, and the supplied labelspace is included in the saved config.

Each `init_config_context()` replaces the previous parsing context. Construct a
new context and pipeline for a dataset with different settings or a different
labelspace. Only one pipeline executes at a time. Construct a new pipeline for
each run; pipelines do not provide a reset operation.

`RunSettings` holds process defaults such as verbosity, thread counts, and timing
options. A new context inherits the current defaults; explicit configuration
overrides them. Constructing a pipeline restores the defaults captured by its
context. Robot IDs and coordinate frames live in `RobotConfig`, and labelspaces
and output paths belong to each `RunContext`; these do not carry over to the next
dataset. Existing YAML keys (`default_num_threads`, `robot_id`, `map_frame`, etc.)
remain at the root of the rendered configuration.

The run's `log_path` is created before modules are constructed. `save()` uses that
directory; `save(output)` overrides the destination for saved artifacts without
changing the run's configured directory. With an empty `log_path`, default saving
and startup logging are disabled, but an explicit save destination still works.
Configure `frontend.keyframe_selector` with
`{type: KeyframeSelector, log_keyframes: true}` to write accepted keyframes to
`<log_path>/frontend/keyframes` during processing. A later save override does not
relocate those streamed archives.

### Image store

`hydra_python.image_store` indexes the image logs Hydra and Khronos write (keyframe archives, track logs) into an image store and reads it back; it does not need the compiled bindings.
See [its README](src/hydra_python/image_store/README.md) and `hydra image-store --help`.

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

After running hydra, you can evaluate the timing performance of various components by
```
# -t will plot the elapsed time against dataset time, omitting it will show distributions
hydra-python timing plot /path/to/results [-t]
```
or
```
hydra-python timing show /path/to/results
```
will show (a very coarse) breakdown of timing by layer.
