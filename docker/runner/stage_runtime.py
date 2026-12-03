#!/usr/bin/env python3
"""Materialize Python packages and the native runtime closure, without dev files."""

import argparse
import json
import re
import shutil
import subprocess
from pathlib import Path

SYSTEM = re.compile(r"^(ld-linux|lib(c|m|pthread|rt|dl|stdc\+\+|gcc_s)\.)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("install", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    libraries = args.output / "lib"
    packages = args.output / "python"
    libraries.mkdir(parents=True)
    packages.mkdir()
    for name in ("hydra_python", "spark_dsg"):
        candidates = list(args.install.glob(f"*/lib/python*/site-packages/{name}"))
        candidates += list(
            args.install.glob(f"*/local/lib/python*/dist-packages/{name}")
        )
        if len(candidates) != 1:
            raise RuntimeError(f"Expected one installed {name}, found {candidates}")

        shutil.copytree(
            candidates[0],
            packages / name,
            symlinks=False,
            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
        )

    plugin = args.install / "khronos/lib/libkhronos.so"
    if not plugin.is_file():
        raise RuntimeError(f"Missing Khronos plugin: {plugin}")

    shutil.copy2(plugin, libraries / plugin.name, follow_symlinks=True)
    pending = [plugin, *packages.rglob("*.so")]
    seen = set()
    closure = {plugin.name: str(plugin)}
    while pending:
        binary = pending.pop()
        real = binary.resolve()
        if real in seen:
            continue

        seen.add(real)
        result = subprocess.run(
            ["ldd", str(binary)], capture_output=True, text=True, check=True
        )
        if "not found" in result.stdout:
            raise RuntimeError(f"Unresolved dependency: {binary}\n{result.stdout}")

        for name, path in re.findall(
            r"^\s*(\S+) => (/\S+)", result.stdout, re.MULTILINE
        ):
            if SYSTEM.match(name):
                continue

            target = libraries / name
            if not target.exists():
                shutil.copy2(path, target, follow_symlinks=True)
                closure[name] = path
                pending.append(Path(path))

    for binary in list(packages.rglob("*.so")) + list(libraries.iterdir()):
        subprocess.run(["strip", "--strip-debug", str(binary)], check=True)

    (args.output / "libraries.json").write_text(json.dumps(closure, indent=2) + "\n")


if __name__ == "__main__":
    main()
