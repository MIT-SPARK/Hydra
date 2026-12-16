#!/usr/bin/env bash
set -eo pipefail
cd /home/ubuntu/colcon_ws
source install/setup.bash
export PYTHONPATH="$PWD/profiling/mp3d/deps:$PWD/.runner-review/region-eval-venv/lib/python3.12/site-packages:${PYTHONPATH:-}"
export ROS_LOG_DIR="$PWD/log/ros"
export SEMANTIC_INFERENCE_MODEL_DIR=/home/ubuntu/.semantic_inference
export YOLO_CONFIG_DIR="$PWD/profiling/graph-tuning-20261214/cache/yolo"
export MPLCONFIGDIR="$PWD/profiling/graph-tuning-20261214/cache/matplotlib"
export NUMBA_CACHE_DIR="$PWD/profiling/graph-tuning-20261214/cache/numba"
export YOLO_AUTOINSTALL=false HF_HUB_OFFLINE=1
export __EGL_VENDOR_LIBRARY_FILENAMES="$PWD/src/hydra/docker/runner/nvidia-egl.json"
export CUDA_VISIBLE_DEVICES=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p "$ROS_LOG_DIR"
exec /home/ubuntu/.semantic_inference/env/bin/python "$@"
