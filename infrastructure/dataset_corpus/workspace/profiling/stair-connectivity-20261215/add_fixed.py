"""Freeze ordered-packet experiments for the tested native place corrections."""

import copy
import hashlib
import json
import subprocess
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Append two resolution comparisons with every frontend packet processed."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    sources = {
        name: subprocess.check_output(
            ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
        ).strip()
        for name in ("hydra", "khronos", "spark_dsg", "semantic_inference")
    }
    libraries = {
        name: hashlib.sha256(
            Path("install/" + name + "/lib/lib" + name + ".so").read_bytes()
        ).hexdigest()
        for name in ("hydra", "khronos")
    }
    originals = [
        json.loads(line)
        for line in (ROOT.parent / "graph-followup-20261215/tasks.jsonl")
        .read_text()
        .splitlines()
    ]
    for resolution in (0.05, 0.1):
        for original in originals:
            if (
                not original["provenance"]["variant"].endswith("stairs-v0.05")
                or original["provenance"]["split"] != "tuning"
            ):
                continue

            task = copy.deepcopy(original)
            variant = f"ordered-v{resolution:g}"
            task["hydra"]["active_window"]["volumetric_map"].update(
                voxel_size=resolution, truncation_distance=3 * resolution
            )
            task["hydra"]["frontend"]["no_packet_collation"] = True
            scene = task["scene"]["scene_id"]
            task["hydra"]["paths"].append(
                "/home/ubuntu/colcon_ws/install/hydra_stair_audit/lib/libhydra_stair_audit.so"
            )
            task["hydra"]["frontend"]["traversability_places"]["sinks"] = [
                {
                    "type": "StairAudit",
                    "path": str(ROOT / "surfaces" / (scene + "-" + variant + ".csv")),
                }
            ]
            task["provenance"].update(
                variant=variant,
                sources=sources,
                native_library_sha256=libraries,
                parent_task_id=original["task_id"],
                experiment="stair-connectivity",
                phase="native-fixes",
            )
            task["task_id"] = task_id(task)
            if not any(previous["task_id"] == task["task_id"] for previous in tasks):
                tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
