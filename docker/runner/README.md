# Minimal Python runner image

The runtime contains Hydra, the Khronos plugin, and their native dependencies, without
ROS nodes, development tools, source trees, or build caches. Build the core image
once; add Habitat or model dependencies only where needed.

## Local test tools

On Ubuntu 24.04, install the OCI tools from the distribution repositories:

```bash
sudo apt-get update
sudo apt-get install --no-install-recommends podman buildah skopeo crun uidmap slirp4netns squashfs-tools
```

Install Apptainer's official non-setuid package following its
[installation instructions](https://apptainer.org/docs/admin/latest/installation.html).
Both rootless Podman and non-setuid Apptainer need working unprivileged user
namespaces. Test namespace and mount support before building large images when
running inside another container.

For NVIDIA GPU testing, the
[CDI toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html)
can be installed without the legacy runtime hooks:

```bash
sudo apt-get install --no-install-recommends nvidia-container-toolkit-base
sudo nvidia-ctk cdi generate --output=/var/run/cdi/nvidia.yaml
nvidia-ctk cdi list
podman run --rm --device nvidia.com/gpu=0 ubuntu:24.04 nvidia-smi -L
```

This requires NVIDIA's package repository and an installed driver. Apptainer uses
`apptainer exec --nv IMAGE.sif nvidia-smi -L`. Use the scheduler-assigned GPU when
running on shared compute.

## Core image

Build from the workspace containing the intended Hydra, Khronos, and native
dependency checkouts. `prepare_context.py` snapshots their native dependency
chain, including small_gicp, and records commit/content identities. Workspace
build settings are preserved; examples, tests, and CPU-specific optimization are
disabled in this container build. Debug sections are stripped from runtime libraries.

```bash
python3 src/hydra/docker/runner/prepare_context.py "$PWD" /tmp/hydra-runner-context
podman build /tmp/hydra-runner-context -t hydra-runner \
  --build-arg BUILD_IMAGE=ros:jazzy-ros-base@sha256:BUILD_IMAGE_DIGEST \
  --build-arg RUNTIME_IMAGE=ubuntu:24.04@sha256:RUNTIME_IMAGE_DIGEST \
  --build-arg HYDRA_REVISION=HYDRA_COMMIT
```

Both bases must use Ubuntu 24.04/Python 3.12 and be pinned by digest. The builder
uses rosdep for system dependencies, then colcon from a clean ROS-underlay shell.
Package locks and native library provenance are retained under `/opt/hydra`.
For repeatable rebuilds, retain the source snapshot, base digests, apt snapshot,
and Python wheel cache alongside the published image digest. Source snapshots
include working changes, so prefer clean, committed release checkouts.

## Running the image

```bash
podman run --rm --userns=keep-id hydra-runner --help
podman save --format oci-archive --output hydra-runner.oci.tar hydra-runner
apptainer build hydra-runner.sif oci-archive://hydra-runner.oci.tar
apptainer exec --cleanenv --no-home hydra-runner.sif hydra --help
```

Bind inputs read-only and use a writable output directory. Apptainer executes as
its caller; rootless Podman can use `--userns=keep-id` for writable bind mounts.
The entrypoint is `hydra`; use `--entrypoint /opt/hydra/venv/bin/python` with Podman
for other Python tools, or invoke that interpreter directly through Apptainer.
Use `/opt/hydra/python/hydra_python/config` for the installed Hydra YAML files.
The venv is relocated during construction, so invoke pip through `python -m pip`.

### Khronos active window

Load `khronos` through `hydra_python.external_plugins("khronos")` before constructing
and running a pipeline with this configuration:

```yaml
active_window:
  type: ActiveWindow
  min_output_separation: 0.0
  detach_object_extraction: false
  volumetric_map: {with_semantics: true}
  projective_integrator:
    semantic_integrator: {type: MLESemanticIntegrator}
```

Load Khronos once per worker process and keep the context open around all pipeline
runs. Native factory registrations currently do not support unloading and
reloading the plugin safely. Release pipelines and their graphs before closing
the context. The library lives at `/opt/hydra/lib/libkhronos.so`; ROS is not needed
at runtime.

In nested environments without a systemd user session, Podman may need
`--cgroup-manager=cgroupfs` and `run --cgroups=disabled`. Builds can use
`--network=host --isolation=chroot`. Verify namespace/mount support on the host;
these options do not grant missing kernel capabilities.
