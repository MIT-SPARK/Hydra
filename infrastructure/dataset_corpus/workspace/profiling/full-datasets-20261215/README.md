# Full four-dataset graph generation

Generation runs on both GPUs with the final settings from Hydra commit `38afb240`.
Two primary workers run one per GPU.
During GT generation, two additional supervisors can each add a recorded ScanNet/3RScan worker on their GPU, for at most four workers overall and two per GPU.
The extra slots require at least 3,500 MiB free GPU memory, 12 GiB available RAM and a one-minute load average no greater than 12; they stop after the GT phase.
Habitat stays limited to the primary slots, and learned generation retains the two-worker limit.
The files in `profiles/` are unmodified snapshots of those eight prepared profiles.
Job expansion changes scene selection and Habitat trajectories, while retaining the mapping, perception, queue and places parameters.

| Dataset | GT scene jobs | Learned scene jobs |
|---|---:|---:|
| MP3D | 90 | 90 |
| HM3D | 181 | 900 |
| ScanNet | 1,513 | 1,613 |
| 3RScan | 1,381 | 1,482 |
| Total | 3,165 | 4,085 |

The learned set includes ScanNet's 100 test recordings and scenes without GT annotations.
`inventory.json` describes every input scene; `gt-exclusions.json` lists scenes without the files required for GT generation.
Eligibility checks file presence; workers validate input contents and retain explicit failure records.
Rescans and repeated ScanNet recordings remain separate scenes.

## Progress and graphs

From the workspace root, open these in separate SSH terminals or tmux panes:

```bash
./graph-status progress --watch
./graph-status resources --watch
```

Both refresh every five seconds; use `--interval 2` for a faster pane.
Ctrl-C closes only the monitor, leaving generation running.
Omit `--watch` for a snapshot, or add `--json` for machine-readable output.
The wrapper also works from any directory when called as `/home/ubuntu/colcon_ws/graph-status`.
The progress pane marks a controller heartbeat older than 30 seconds in red.
The resource pane separates current usage from admission thresholds: thresholds are checked before starting extra jobs, rather than enforced as hard limits on already-running graphs.
NVIDIA metrics degrade to an explicit warning if `nvidia-smi` is unavailable.
`resource_limits.py` owns the displayed extra-worker thresholds; monitoring commands are read-only.

The original plain-text command remains available:

```bash
python3 profiling/full-datasets-20261215/status.py
```

`progress.json` is refreshed every ten seconds.
`index.csv` lists each validated graph, its scene, mode, island, frame and packet counts, node counts, warnings and SHA-256.
The `graph` column contains the exact `backend/dsg.sparkdsg` path; `directory` contains its complete result directory, including the mesh and image store.
Graphs are stored under `results/DATASET/MODE/TASK_ID/`.
Partial scene jobs can already have validated graph entries when a later disconnected component is still being processed.

Each `jobs/JOB_ID/` directory retains its immutable standard task manifest, attempt logs, frame-progress record, partial results and final summary.
The SQLite ledger `jobs.sqlite3` provides transactional scheduling and restart state.
Completed results are validated and reused on restart.

## Coverage and priority

Complete recorded sequences use the prepared frame stride: ScanNet stride 5 and 3RScan stride 1.
Habitat scenes use frozen whole-island coverage routes instead of the pilot-only stair corridors.
Stations cover sampled 1.5 m horizontal cells and 0.75 m height bands, with four yaw directions, horizontal/downward views, and additional side/down stair views during height-changing travel.
Continuous navigation paths are sampled every 20 cm between stations.
`trajectories/DATASET/SCENE/scenes.json` records pose hashes, navigation settings, area coverage, unreachable targets and excluded components smaller than 5 square meters.
Its sample-proximity measurement describes spatial route coverage, not observed reconstruction coverage.
Separate connected components produce separate graphs; the same frozen poses are used for GT and learned perception.

All pending/running GT jobs precede learned jobs.
Runtime failures are retried once and retained as failures if the retry fails; missing or unreadable input files are recorded as blocked inputs.
The learned phase begins after every GT scene job has either completed or has an explicit terminal failure/input record.
No learned predictions are substituted for missing GT.
Each native graph runs in its own process to preserve plugin isolation across disconnected components.

## Runtime protection and resuming

The controller is detached from the terminal and protected by a singleton lock.
Each scene worker also holds a file lock, allowing a restarted controller to distinguish live workers from interrupted jobs.
The controller checks storage and pauses new work below 75 GiB free; it does not remove prior results.
Source commits and installed Hydra/Khronos library hashes are checked against `metadata.json` before processing.
Model checkpoint and tokenizer hashes are pinned there as well.
Use separate worktrees and build/install directories for other code changes while this corpus is running.

If the controller has exited, resume with the same environment:

```bash
bash profiling/full-datasets-20261215/env.sh profiling/full-datasets-20261215/run.py
```

Do not launch a second controller while the singleton lock is held.
`driver.log` records the active detached controller.
`execution-fixes.json` explains the initial multi-graph process isolation correction; prior failed attempt logs and validated outputs are retained.
