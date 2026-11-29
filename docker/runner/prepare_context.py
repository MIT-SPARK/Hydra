#!/usr/bin/env python3
"""Snapshot just the native dependency chain into a disposable OCI build context."""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

import yaml

SOURCES = (
    "config_utilities/config_utilities",
    "hydra/hydra",
    "khronos/khronos",
    "kimera_pgmo/kimera_pgmo",
    "kimera_rpgo",
    "pose_graph_tools/pose_graph_tools",
    "spatial_hash",
    "small_gicp",
    "spark_dsg",
    "teaser_plusplus",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=False, parents=True)
    revisions = {}
    for relative in SOURCES:
        source = args.workspace / "src" / relative
        revision = subprocess.check_output(
            ["git", "-C", str(source), "rev-parse", "HEAD"], text=True
        ).strip()
        target = args.output / "src" / relative
        manifest = args.output / "manifests" / relative / "package.xml"
        manifest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / "package.xml", manifest)
        shutil.copytree(
            source,
            target,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", ".pytest_cache", "build", "*.egg-info"
            ),
        )
        digest = hashlib.sha256()
        for path in sorted(target.rglob("*")):
            if path.is_file():
                digest.update(str(path.relative_to(target)).encode())
                digest.update(path.read_bytes())

        revisions[relative] = {
            "revision": revision,
            "content_sha256": digest.hexdigest(),
        }

    defaults = yaml.safe_load((args.workspace / "colcon_defaults.yaml").read_text())
    defaults["build"]["cmake-args"].extend(
        [
            "-DBUILD_TESTING=OFF",
            "-DSPARK_DSG_BUILD_EXAMPLES=OFF",
            "-DBUILD_WITH_MARCH_NATIVE=OFF",
        ]
    )
    (args.output / "colcon_defaults.yaml").write_text(yaml.safe_dump(defaults))
    recipe = Path(__file__).parent
    for name in ("Dockerfile", "stage_runtime.py", "requirements.txt"):
        shutil.copy2(recipe / name, args.output / name)

    (args.output / "sources.json").write_text(json.dumps(revisions, indent=2) + "\n")


if __name__ == "__main__":
    main()
