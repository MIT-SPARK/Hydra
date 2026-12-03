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

## Build Habitat and inference images

Build the core image first, then choose Habitat for scene rendering or inference
for YOLOE and SigLIP2 support. Use the core image's ID to select that exact build:

```bash
cd src/hydra/docker/runner
runner_image="$(podman image inspect --format '{{.Id}}' hydra-runner)"
podman build -f Dockerfile.habitat -t hydra-runner-habitat \
  --build-arg RUNNER_IMAGE="$runner_image" .
podman build -f Dockerfile.inference -t hydra-runner-inference \
  --build-arg RUNNER_IMAGE="$runner_image" .
```

To include both, build inference on the Habitat image:

```bash
habitat_image="$(podman image inspect --format '{{.Id}}' hydra-runner-habitat)"
podman build -f Dockerfile.inference -t hydra-runner-habitat-inference \
  --build-arg RUNNER_IMAGE="$habitat_image" \
  --build-arg BUILD_IMAGE="$runner_image" .
```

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

## Run with a GPU

For Podman, follow the [NVIDIA CDI setup instructions](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html),
then select a GPU with `--device`:

```bash
podman run --rm --userns=keep-id --device nvidia.com/gpu=0 \
  hydra-runner-habitat-inference --help
```

For Apptainer, export and convert the desired image as above, then add `--nv`
to `apptainer exec`. GPU inference requires a driver supporting CUDA 12.8.
Mount model weights read-only with `--volume /weights:/weights:ro` in Podman
or `--bind /weights:/weights:ro` in Apptainer. To relocate Ultralytics settings,
set `YOLO_CONFIG_DIR` to an existing writable parent directory.
