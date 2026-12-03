# Python runner image

This image provides Hydra's Python tools and the Khronos library.

## Build

Install Podman and Python 3 with PyYAML on the build machine.
Run these commands from the workspace root, with Hydra, Khronos, and their
dependencies checked out under `src`.
Choose a context path that does not already exist, and replace the two digest
placeholders with the SHA256 digests of the base images.

```bash
python3 src/hydra/docker/runner/prepare_context.py "$PWD" /tmp/hydra-runner-context
podman build -t hydra-runner \
  --build-arg BUILD_IMAGE=docker.io/library/ros:jazzy-ros-base@sha256:BUILD_IMAGE_DIGEST \
  --build-arg RUNTIME_IMAGE=docker.io/library/ubuntu:24.04@sha256:RUNTIME_IMAGE_DIGEST \
  --build-arg HYDRA_REVISION="$(git -C src/hydra rev-parse HEAD)" \
  /tmp/hydra-runner-context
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
