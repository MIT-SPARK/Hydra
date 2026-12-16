# Dataset corpus tools

This directory preserves the workspace tools used to generate and monitor MP3D, HM3D, ScanNet, and 3RScan scene graphs.
The `workspace/` tree mirrors their paths relative to `/home/ubuntu/colcon_ws`.
It includes the current frontend-only controller, the earlier online-backend controller, their frozen profiles and input manifests, validation tools, and the tuning scripts that produced the profiles.
Generated graphs, image stores, live SQLite ledgers, logs, model weights, navigation caches, and source datasets remain external artifacts.

## Restore the tools

Copy the archived files into a stopped ROS workspace, preserving the relative paths:

```bash
cp -a infrastructure/dataset_corpus/workspace/. /home/ubuntu/colcon_ws/
cd /home/ubuntu/colcon_ws
gzip -dk profiling/full-datasets-20261216/inventory.json.gz
gzip -dk profiling/full-datasets-20261216/jobs.jsonl.gz
```

Other large JSON inputs are also compressed with gzip; decompress them before running the corresponding validation or historical tools.
Do not overwrite controller scripts in an active run.
The snapshots retain their original workspace, mirror, model, and environment paths; review those settings before using another machine.
Frozen `metadata.json` files describe the original runtime and must match the source commits, installed libraries, profiles, and models when resuming that runtime.
For a new runtime, generate fresh inventory, metadata, and task identities in a new run directory instead of mixing artifacts from different configurations.
The detailed scheduling, result layout, and restart instructions are in each run's `README.md`.

## Monitor a restored run

```bash
./graph-status progress --watch
./graph-status resources --watch
```

The current wrapper targets `profiling/full-datasets-20261216`.
GT jobs run before learned jobs, with up to six GT workers across two GPUs and admission checks for CPU load, RAM, and GPU memory.
The current worker saves each frontend result and invokes backend graph update functors once in a separate process.

`capture.json` records the captured workspace paths and original runtime file hashes.
Archived Python files follow repository formatting; formatting the archive does not modify the running workspace copies.
The original source pipeline commit is `264e1435`; this tools branch is based on that commit so publishing it does not require changing the active checkout.
