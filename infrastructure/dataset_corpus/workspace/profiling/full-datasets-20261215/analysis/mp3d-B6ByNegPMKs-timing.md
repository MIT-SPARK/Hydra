# MP3D B6ByNegPMKs timing review

The completed annotation run exposes two scaling problems: repeated traversability place processing in the frontend and repeated whole-graph region clustering in the backend.
The scene's large coverage route amplifies both costs.
The saved measurements explain the progressive slowdown much more directly than GPU contention or object extraction.

## Run and outputs

- Main component task: `4329a63ebaf567435226e95ea035ae0586c1bd667ca2268566d96963bce2ac83`.
- Main component duration: **12,208.70 seconds (3 h 23 min 29 s)**, including initialization, processing, shutdown, and saving.
- Processed frames: **36,624**, from a route containing 36,628 poses; four poses did not produce processed input frames. The existing timing data does not establish why those four were rejected.
- Map output packets and frontend packets: **7,326 each**. The worker validated these counts; there is no indication of frontend packet loss.
- Final main graph: **30,456 places, 675 objects, 279 regions**. These counts alone do not establish segmentation or coverage quality.
- Complete scene worker, including the small second component and validation: **12,329.60 seconds (3 h 25 min 30 s)**.
- Small second component: 120 frames, 59.06 seconds, 109 places, no objects, and three regions. Its `no_objects` warning warrants checking only if objects are expected in that isolated 5.35 m² area; it does not explain the long main run.

Artifacts are under `../results/mp3d/annotations/4329a63ebaf567435226e95ea035ae0586c1bd667ca2268566d96963bce2ac83/` relative to this report.
The important inputs are `result.json`, `timing_stats.csv`, and `timing/*_timing_raw.csv`.
The scene-level validated summary is `../jobs/f749cd51abd29b74a183f55dd412e42cb4f16791bcc2ce8539f16e821744413d/summary.json`.
Machine-readable aggregates from this review are in `mp3d-B6ByNegPMKs-timing.json` beside this report.

## Measurements

| Timer | Calls | Accumulated elapsed | Mean | First / last input-time quarter mean |
| --- | ---: | ---: | ---: | ---: |
| `frontend/spin` | 7,326 | 197.32 min | 1.616 s | 0.495 / 2.813 s |
| `traversability/clustering` | 7,326 | 157.07 min | 1.286 s | 0.395 / 2.243 s |
| `backend/spin` | 863 | 198.04 min | 13.769 s | See region clustering below |
| `backend/region_clustering` | 864 | 198.84 min | 13.808 s | 1.617 / 70.078 s |
| `active_window/all` | 36,624 | 7.98 min | 0.0131 s | 0.0111 / 0.0156 s |
| `traversability/estimate` | 7,326 | 10.80 min | 0.0885 s | 0.0388 / 0.1279 s |
| `frontend/merge_graph` | 7,326 | 7.81 min | 0.0640 s | 0.0166 / 0.1144 s |
| `frontend/mesh_compression` | 7,326 | 6.10 min | 0.0499 s | 0.0282 / 0.0699 s |

These are elapsed scope measurements, not CPU samples.
Timers nest, and frontend/backend execute concurrently, so their totals must **not** be added or treated as disjoint percentages of runtime.
Quarter means use four equal ranges of input timestamps, rather than four equal numbers of calls; the backend has far fewer calls later in the route.
The final region-clustering call has timestamp zero and takes **73.87 seconds**; it is included in the overall total but excluded from the input-time quarters.

## Issues

### 1. Traversability clustering repeatedly processes growing retained state

Traversability clustering accounts for approximately **80% of accumulated frontend spin time** and becomes **5.7 times slower** between the first and last input-time quarters.
The frontend as a whole grows by the same factor, making this the strongest explanation for the declining frame rate.
Its last-quarter mean of 2.813 seconds per frontend packet corresponds to roughly 1.8 input frames/second at the normal five-frame map update interval, matching the observed late throughput.

In `src/hydra/hydra/src/places/region_growing_traversability_clustering.cpp`, `initializeVoxels()` scans the retained traversability layer, and `updatePlaceNodesInDsg()` and `updatePlaceEdgesInDsg()` iterate all retained regions.
For multi-surface processing, `pruneRegions()` retains inactive regions that still contain voxels.
Place attribute updates rebuild boundaries and compute 32 footprint rays per region under this run's configuration.
These are concrete sources of growing repeated work, although the existing single clustering timer cannot distinguish their individual contributions.

The preferred investigation is finer substage timing followed by updating only affected regions, boundaries, and edges while preserving archived floor and stair connectivity.
Increasing the place radius or reducing orientation bins is a possible experiment, but can change geometric quality and should be measured against the prepared configuration.

### 2. Open-vocabulary regions are rebuilt from the complete place graph repeatedly

Region clustering rises from **1.62 seconds** per call in the first input-time quarter to **70.08 seconds** in the last quarter.
Its maximum is **87.04 seconds**, and its overall 95th percentile is **67.12 seconds**.
It consumes almost all of the measured backend spin scope.

`OpenVocabRegionsUpdateFunctor::call()` clears previous regions and reclusters the source place layer on each invocation.
`AgglomerativeIBClustering::cluster()` constructs a fresh workspace from node features, scores candidate edges, and uses `std::min_element` over the candidate edge map on each merge iteration.
This repeated full candidate scan is a specific algorithmic scaling concern; it is not yet separately timed from scoring and graph reconstruction.

Useful changes to evaluate are an update cadence or dirty-state threshold with a guaranteed final refresh, reuse of unaffected clustering state, and a minimum-priority structure with correct invalidation of changed edge scores.
The final refresh is important: the saved graph should reflect the complete input even when intermediate region updates are throttled.
Backend optimization alone will leave the approximately 197-minute frontend workload, so both bottlenecks need attention.

### 3. Coverage route size multiplies the scaling costs

The main route covers approximately **1,313 m²**, visits **932 stations**, and travels **2,607 m**, with 36,628 poses.
The route is deliberately dense to support whole-scene and stair coverage.
The route size is a workload multiplier, while the rising per-update clustering costs explain why the later frames are disproportionately expensive.
A shorter route should be evaluated through redundant-view removal and coverage checks, rather than simply truncating the scene or removing stair observations.

### 4. Other measured stages do not explain the multi-hour runtime

Active-window processing averages **13 ms/frame** and rises only moderately across the run.
Object detection averages **0.260 ms/frame** and tracking **0.268 ms/frame**.
Mesh compression, graph merging, and traversability estimation also grow, but remain substantially smaller than the two clustering costs.
Rendering, Python image encoding, and individual clustering internals are not separately instrumented by these timers, so their costs cannot be isolated from this export.
There is no evidence here of a deadlock or missing frontend updates.

## Recommended order

1. Add substage measurements to traversability clustering and region clustering in an isolated development checkout.
2. Optimize repeated traversability work while preserving the multi-floor connectivity behavior.
3. Reduce repeated whole-graph region work and its linear candidate-edge search per merge.
4. Compare graph quality, stairs, coverage, and runtime on a frozen pilot route before changing the corpus settings.

This review did not change the active corpus configuration, source checkout, or running workers.
