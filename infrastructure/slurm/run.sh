#!/usr/bin/env bash
# Site-specific resource requests belong in sbatch arguments, not in the worker.
set -euo pipefail
: "${HYDRA_IMAGE:?Set HYDRA_IMAGE to a prebuilt SIF file}"
: "${HYDRA_MANIFEST:?Set HYDRA_MANIFEST to the task manifest}"
: "${HYDRA_OUTPUT:?Set HYDRA_OUTPUT to the shared result directory}"
: "${SLURM_ARRAY_TASK_ID:?Submit this script as an array}"
runtime="${HYDRA_RUNTIME:-singularity}"
scratch="${SLURM_TMPDIR:-${TMPDIR:-/tmp}}/hydra-${SLURM_JOB_ID}-${SLURM_ARRAY_TASK_ID}"
mkdir -p "$scratch" "$HYDRA_OUTPUT"
args=(exec --cleanenv --no-home
      --bind "${HYDRA_DATA_ROOT:?Set HYDRA_DATA_ROOT}:$HYDRA_DATA_ROOT:ro"
      --bind "$HYDRA_MANIFEST:$HYDRA_MANIFEST:ro"
      --bind "$HYDRA_OUTPUT:$HYDRA_OUTPUT:rw" --bind "$scratch:$scratch:rw"
      --env "SLURM_CPUS_PER_TASK=${SLURM_CPUS_PER_TASK:-4}"
      --env "OPENBLAS_NUM_THREADS=1,OMP_NUM_THREADS=1")
if [[ -n "${HYDRA_WEIGHTS_ROOT:-}" ]]; then
    args+=(--bind "$HYDRA_WEIGHTS_ROOT:$HYDRA_WEIGHTS_ROOT:ro"
           --env "SEMANTIC_INFERENCE_MODEL_DIR=$HYDRA_WEIGHTS_ROOT")
fi
if [[ "${HYDRA_GPU:-0}" == 1 ]]; then
    args+=(--nv)
    if [[ -n "${CUDA_VISIBLE_DEVICES:-}" ]]; then
        args+=(--env "CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES")
    fi
fi
exec "$runtime" "${args[@]}" "$HYDRA_IMAGE" hydra dataset run "$HYDRA_MANIFEST" \
    --index "$SLURM_ARRAY_TASK_ID" --output "$HYDRA_OUTPUT" --scratch "$scratch"
