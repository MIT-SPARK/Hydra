#!/usr/bin/env bash
set -euo pipefail

case "${1:-}" in
    -h|--help)
        printf 'Usage: %s WORKSPACE [PODMAN_BUILD_OPTIONS...]\n' "$0"
        exit 0
        ;;
    '')
        printf 'Usage: %s WORKSPACE [PODMAN_BUILD_OPTIONS...]\n' "$0" >&2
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
    "$@" "$context_root/context"
