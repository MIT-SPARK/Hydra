#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s WORKSPACE [core|inference|habitat|all] [PODMAN_BUILD_OPTIONS...]\n' "$0"
    printf 'Default: core. The all target adds Habitat on top of inference.\n'
}

case "${1:-}" in
    -h|--help)
        usage
        exit 0
        ;;
    '')
        usage >&2
        exit 1
        ;;
esac

resolve_image() {
    local image=$1
    printf 'Resolving %s\n' "$image" >&2
    local image_id
    image_id=$(podman pull --quiet "$image") || return

    local digest
    digest=$(podman image inspect --format '{{.Digest}}' "$image_id") || return
    if [[ ! $digest =~ ^sha256:[a-f0-9]{64}$ ]]; then
        printf 'Unable to resolve SHA256 digest for %s\n' "$image" >&2
        return 1
    fi

    printf '%s@%s\n' "$image" "$digest"
}

workspace=$(cd -- "$1" && pwd)
shift
target=core
case "${1:-}" in
    core|inference|habitat|all)
        target=$1
        shift
        ;;
    -h|--help)
        usage
        exit 0
        ;;
    ''|-*) ;;
    *)
        printf 'Unknown runner target: %s\n' "$1" >&2
        usage >&2
        exit 1
        ;;
esac

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
hydra_revision=$(git -C "$workspace/src/hydra" rev-parse HEAD)
context_root=$(mktemp -d "${TMPDIR:-/tmp}/hydra-runner.XXXXXXXX")
trap 'rm -rf -- "$context_root"' EXIT

python3 "$script_dir/prepare_context.py" "$workspace" "$context_root/context"
build_image=$(resolve_image docker.io/library/ros:jazzy-ros-base)
runtime_image=$(resolve_image docker.io/library/ubuntu:24.04)
podman build --tag hydra-runner \
    --build-arg "BUILD_IMAGE=$build_image" \
    --build-arg "RUNTIME_IMAGE=$runtime_image" \
    --build-arg "HYDRA_REVISION=$hydra_revision" \
    "$@" --iidfile "$context_root/core.id" "$context_root/context"

core_image=$(cat "$context_root/core.id")
runner_image=$core_image
if [[ $target == inference || $target == all ]]; then
    cp -a "$script_dir" "$context_root/inference"
    cp -a "$workspace/src/semantic_inference/semantic_inference" "$context_root/inference/semantic_inference"
    podman build --file "$script_dir/Dockerfile.inference" --tag hydra-runner-inference \
        --build-arg "RUNNER_IMAGE=$core_image" \
        --build-arg "BUILD_IMAGE=$core_image" \
        "$@" --iidfile "$context_root/inference.id" "$context_root/inference"
    runner_image=$(cat "$context_root/inference.id")
fi

if [[ $target == habitat || $target == all ]]; then
    image_tag=hydra-runner-habitat
    if [[ $target == all ]]; then
        image_tag=hydra-runner-inference-habitat
    fi

    podman build --file "$script_dir/Dockerfile.habitat" --tag "$image_tag" \
        --build-arg "RUNNER_IMAGE=$runner_image" \
        --build-arg "BUILD_IMAGE=$core_image" \
        "$@" --iidfile "$context_root/habitat.id" "$script_dir"
fi
