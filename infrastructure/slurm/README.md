# Slurm dataset jobs

Build an Apptainer image and plan `tasks.jsonl` before submitting jobs. Mount
input paths at the same absolute locations used when planning.

```bash
export HYDRA_RUNTIME=apptainer
export HYDRA_IMAGE=/shared/images/hydra-runner.sif
export HYDRA_DATA_ROOT=/shared/datasets
export HYDRA_MANIFEST=/shared/datasets/tasks.jsonl
export HYDRA_OUTPUT=/shared/results
mkdir -p "$HYDRA_OUTPUT"
sbatch --array=0-9%4 --cpus-per-task=4 --mem=16G --time=02:00:00 \
  --output=/shared/results/slurm-%A_%a.log run.sh
```

Set the array end to the task count minus one. For inference, use an inference
image, export `HYDRA_GPU=1` and `HYDRA_WEIGHTS_ROOT=/shared/weights`, and add
`--gpus=1` to `sbatch`. The worker uses `SLURM_TMPDIR` for scratch when available.
