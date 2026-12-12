# Region evaluation

Evaluate rooms from a saved dataset run:

```bash
hydra dataset evaluate-regions /results/TASK_ID
```

See the [dataset runner guide](../../doc/dataset_runner.md#region-evaluation) for annotation settings and outputs.
The same scorer supports HM3D and MP3D, GVD places and traversability places.
Reconstruction and image encoding use the ordinary dataset runner.

## HM3D benchmark

The eight-scene HM3D-SEM benchmark is defined by [HOV-SG](https://github.com/hovsg/HOV-SG/tree/d6e65a53c8be6faec3f01f00d1644d967f89e605), and also used by [FOUND-IT, Section IV-C](https://arxiv.org/html/2605.25371v1#S4.SS3).
Use the pinned HOV-SG metadata for these scenes:

```text
00824-Dd4bFSTQ8gi  00829-QaLdnwvtxbs  00843-DYehNKdT76V  00861-GLAQ4DNUx5U
00862-LT9Jq6dN3Ea  00873-bxsVRursffK  00877-4ok3usBNeis  00890-6s7QHgap2fW
```

Generate `hm3dsem_walks` and `scene_info.json` with HOV-SG's dataset preparation instructions, including its floor separation metadata and manual region categories.
Pass the prepared `scene_info.json` through `evaluation.regions.reference`.
Use `trajectory: {type: hovsg, poses: '/path/to/HOV-SG/hovsg/data/hm3dsem/metadata/poses/{scene_id}.txt'}` in dataset options to reconstruct the corresponding views.
Retain the full reference trajectory for ground-truth preparation, even when subsampling Hydra's input frames.
For published comparisons, use the same fixed room vocabulary across scenes, taken from the unique `Region Category` entries in `Per_Scene_Region_Labels.csv`.
Record the image/text encoder and prompt template in the dataset task.

> Hydra scores its native place footprints and reports reference coverage.
> It does not extrapolate regions under furniture or apply FOUND-IT's dense benchmark adaptation.
> Ground-truth-room semantic accuracy uses mean place features; generated-region label accuracy is reported separately.
> These choices must accompany comparisons with published results.

The overlap metric uses a 5 cm nearest-point radius, cloud-relative 5 cm voxel downsampling, and independent best matches per predicted/reference room.
Its directional point-count fractions follow HOV-SG, rather than one-to-one IoU matching.
Scores use Hydra's Z-up coordinates, with projection onto XY and separate floors.
GT-room semantic accuracy compares category names exactly, counts missing room features as errors, and is independent of the predicted partition.
It does not reproduce HOV-SG's view-selection classifier or its human-judged semantic accuracy.
FOUND-IT's public code does not currently include its room benchmark; compatibility with it follows the published evaluation description.

## Compare clustering methods

Build Hydra with `HYDRA_BUILD_EVALUATION=ON` and Python bindings, then source the workspace.
Copy [`region_benchmark.yaml`](region_benchmark.yaml), list saved result directories, and run:

```bash
python3 src/hydra/hydra/eval/region_benchmark.py /path/to/benchmark.yaml
```

The optional driver freezes saved place features, concentrations and edges for every case and calls the shared evaluator on each partition.
It supports either dataset; ground truth never enters the clustering executable.
Outputs include JSON, per-scene CSV, repeated clustering timing, and optional leave-one-scene-out parameter selection.
`--scene SCENE_ID` limits the selected inputs.
Cases may set `kappa_max` to clip saved concentrations; they cannot recover concentrations above the reconstruction's original cap.
Stop reconstruction before collecting final timing measurements.

For per-floor geometry diagnostics:

```python
from hydra_python.evaluation.region_results import plot_region_result

plot_region_result('/results/TASK_ID')
```
