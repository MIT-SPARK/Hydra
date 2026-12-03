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
