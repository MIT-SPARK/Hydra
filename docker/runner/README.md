# Python runner image

This image provides Hydra's Python tools and the Khronos library.

## Build

Install [Podman](https://podman.io/docs/installation), Git, and Python 3 with
PyYAML on the build machine.
Run this command from the workspace root, with Hydra, Khronos, and their
dependencies checked out under `src`.

```bash
src/hydra/docker/runner/build.sh "$PWD"
```

The script selects the base images and Hydra commit automatically. Base-image
tags such as `ubuntu:24.04` can change; a SHA256 digest identifies one exact image.
The script resolves these digests to fix the base versions for each build.

Additional arguments are passed to `podman build`, for example
`src/hydra/docker/runner/build.sh "$PWD" --tag my-runner`.

## Run with Podman

```bash
podman run --rm --userns=keep-id hydra-runner --help
```

Replace `--help` with a Hydra subcommand and its arguments.
To access input and output directories, add `--volume /datasets:/datasets:ro`
and `--volume /results:/results:rw` before the image name, using existing host
directories in place of `/datasets` and `/results`.

For Python scripts, set `--entrypoint /opt/hydra/venv/bin/python` before the image
name and pass the mounted script's path after it.

## Run with Apptainer

Install [Apptainer](https://apptainer.org/docs/admin/latest/installation.html),
then convert the image and run it:

```bash
podman save --format oci-archive --output hydra-runner.oci.tar hydra-runner
apptainer build hydra-runner.sif "oci-archive://$PWD/hydra-runner.oci.tar"
apptainer exec --cleanenv --no-home hydra-runner.sif hydra --help
```

Add `--bind /datasets:/datasets:ro --bind /results:/results:rw` before the SIF path
to mount input and output directories. For Python scripts, replace `hydra` with
`/opt/hydra/venv/bin/python` and pass the mounted script's path.

## Optional capabilities

`Dockerfile.habitat` builds `hydra-runner-habitat` from a digest-pinned runner.
It compiles pinned Habitat-Sim 0.3.3 and its Magnum submodules for Python 3.12,
with headless EGL and no Bullet. The builder strips native debug symbols. Only
installed wheels and the EGL/OpenGL runtime enter the final image; source trees,
compilers, and wheel caches stay in the builder. Revision and installed-package
records remain under `/opt/hydra`. Validate rendering on the target GPU/driver;
importing Habitat alone does not establish GPU compatibility.
The image includes NVIDIA's EGL vendor metadata; the container runtime supplies
driver libraries through Apptainer `--nv` or Podman CDI.

`Dockerfile.inference` builds `hydra-runner-inference` from a digest-pinned runner
with CUDA 12.8 PyTorch, YOLOE, and Transformers for SigLIP2. These GPU dependencies
make it substantially larger than the core image. Weights stay on read-only
external mounts. Model adapters and their configuration are supplied by callers.
Ultralytics writes settings beneath `/tmp`; set `YOLO_CONFIG_DIR` to an existing
writable parent directory to relocate them.
Build this on a Habitat runner for rendering and prediction in one process.
Wheelhouses are mounted during installation so compressed wheels do not remain
in runtime layers. Both builds record resolved package versions; retain their
builder images/wheel caches as well as final digests to reproduce transitive
dependencies. The runtime invokes pip through `python -m pip` because its venv is relocated.

`BUILD_IMAGE` optionally selects a separate digest-pinned runner as the capability
builder, allowing expensive Habitat/PyTorch layers to survive Hydra-only rebuilds.
It must use the same Ubuntu/Python ABI as `RUNNER_IMAGE`.

```bash
cd src/hydra/docker/runner
podman build -f Dockerfile.habitat -t hydra-runner-habitat \
  --build-arg RUNNER_IMAGE=registry.example/hydra-runner@sha256:DIGEST .
podman build -f Dockerfile.inference -t hydra-runner-inference:habitat \
  --build-arg RUNNER_IMAGE=registry.example/hydra-runner-habitat@sha256:DIGEST .
singularity pull hydra-runner.sif docker://registry.example/hydra-runner@sha256:DIGEST
singularity exec --cleanenv --no-home --bind /datasets:/datasets:ro \
  --bind /results:/results:rw hydra-runner.sif hydra --help
podman run --rm --userns=keep-id -v /datasets:/datasets:ro -v /results:/results:rw \
  hydra-runner --help
```

Add `--nv` for Singularity GPU jobs. Podman GPU setup follows the site's NVIDIA CDI
configuration. Images run as the caller under Singularity; use `keep-id` with
rootless Podman for writable bind mounts. Image construction/pulling should happen
once outside job arrays, not independently on each worker.

Before deployment, exercise a small posed RGB-D sequence through the Python
bindings under both runtimes. Validate the saved graphs and confirm that
read-only inputs and arbitrary user IDs work.
