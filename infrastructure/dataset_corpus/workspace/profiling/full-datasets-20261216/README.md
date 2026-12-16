# Full dataset run with deferred backend updates

This run generates frontend-only results for every scene, then applies backend graph updates once to each saved frontend graph.
All GT annotation scene jobs finish or receive explicit failure records before learned perception starts.
Each native frontend or backend runs in a separate process to avoid plugin factory lifetime issues.
The cancelled December 15 run remains a separate archive; its final graphs are not mixed with this run's new task identities.
Previously frozen Habitat routes are reused as inputs where available, and new routes use the same whole-island and stair-view policy.

| Dataset | GT scene jobs | Learned scene jobs |
| --- | ---: | ---: |
| MP3D | 90 | 90 |
| HM3D | 181 | 900 |
| ScanNet | 1,513 | 1,613 |
| 3RScan | 1,381 | 1,482 |
| Total | 3,165 | 4,085 |

Habitat islands of at least 5 m² generate separate graphs, so graph counts can exceed scene counts.
Profiles retain frontend packet collation disabled, both input queues bounded to five packets, and blocking pushes to the frontend.

## Monitor

From `/home/ubuntu/colcon_ws`, run these in separate terminals:

```bash
./graph-status progress --watch
./graph-status resources --watch
```

Refresh defaults to five seconds; use `--interval 2` for a shorter interval.
Ctrl-C closes only the monitor.
Restart an already-open monitor to switch it from the cancelled run to this run.
The worker stage displays `front` during route preparation/model startup/frontend generation and `back` during the one deferred pass.
Encoded-frame progress is refreshed every 100 frames and counts the current Habitat component.

`progress.json` is the controller heartbeat; `jobs.sqlite3` is the authoritative transactional ledger.
`index.csv` lists validated final graphs alongside their saved frontend graphs and directories, timings, counts, and fingerprints.
`driver.log` records starts and finishes; `jobs/JOB_ID/attempt-N.log` contains each scene's combined logs.
`admission.json` records current memory/load observations.

## Resource policy

GT processing permits up to six scene workers total, up to three per GPU.
Each GPU has one primary slot, which can process any dataset, and up to two extra slots limited to recorded ScanNet/3RScan GT scenes.
This admits at most one Habitat renderer on each GPU.
Learned processing permits one worker per GPU, two total.
All slots require at least 12 GiB available RAM and one-minute load at most 28.
A primary needs 5,500 MiB free GPU memory; each extra needs 3,000 MiB and all workers already on that GPU must have encoded 100 frames or reached the CPU backend stage.
These are admission thresholds, not mid-run termination limits.
Admission pauses below 75 GiB free disk space or when resource queries fail.
Software changes pause scheduling; metadata freezes the source commits, installed native library hashes, model files, profiles, and inventory.

## Results

```text
results/DATASET/MODE/frontend/FRONTEND_TASK_ID/frontend/dsg.sparkdsg
results/DATASET/MODE/frontend/FRONTEND_TASK_ID/frontend/mesh.ply
results/DATASET/MODE/backend/BACKEND_TASK_ID/backend/dsg.sparkdsg
results/DATASET/MODE/backend/BACKEND_TASK_ID/backend/mesh.ply
```

The frontend result preserves its image store and raw frontend timing samples.
The backend result includes the final graph and one region-clustering timing sample; generation timings are preserved under `frontend_timing/`.
The backend pass applies configured graph update functors using saved poses; it does not replay pose-graph optimization.
Workers validate graph/mesh/image-store artifacts, frame and frontend packet counts, and the 0.75 m region height-span limit before indexing results.
Retries reuse validated frontend results and completed backend results.

## Resume

Only one controller should run; it holds `controller.lock`.
Do not start the cancelled run's controller or auxiliary supervisors.
After an interruption, the controller recovers jobs whose worker locks are no longer held, preserving attempt logs and complete graph outputs.

```bash
setsid -f bash profiling/full-datasets-20261216/env.sh profiling/full-datasets-20261216/run.py > profiling/full-datasets-20261216/driver.log 2>&1 < /dev/null
```
