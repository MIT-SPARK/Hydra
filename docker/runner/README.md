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

Choose a target to add inference (YOLOE and SigLIP2), Habitat scene rendering,
or both. Each command builds the core image and the requested layers, reusing
cached build steps when available.

Inference targets also require `semantic_inference` checked out under `src`.

| Target | Resulting image | Capabilities |
| --- | --- | --- |
| `core` (default) | `hydra-runner` | Hydra and Khronos |
| `inference` | `hydra-runner-inference` | Core + inference |
| `habitat` | `hydra-runner-habitat` | Core + Habitat |
| `all` | `hydra-runner-inference-habitat` | Core + inference + Habitat |

```bash
src/hydra/docker/runner/build.sh "$PWD" inference
src/hydra/docker/runner/build.sh "$PWD" habitat
src/hydra/docker/runner/build.sh "$PWD" all
```

The `all` target adds Habitat on top of inference. Each layer uses the exact
image built by the script. Additional arguments are passed to every
`podman build`, for example `--jobs 4`. Add `--tag my-runner` to also give the
resulting image a custom tag.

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
  hydra-runner-inference-habitat --help
```

For Apptainer, export and convert the desired image as above, then add `--nv`
to `apptainer exec`. GPU inference requires a driver supporting CUDA 12.8.
Mount model weights read-only with `--volume /weights:/weights:ro` in Podman
or `--bind /weights:/weights:ro` in Apptainer. To relocate Ultralytics settings,
set `YOLO_CONFIG_DIR` to an existing writable parent directory.
