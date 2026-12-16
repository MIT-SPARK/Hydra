"""Evaluate the tested resolution-independent body clearance correction."""

import copy
import hashlib
import json
import subprocess
from pathlib import Path

from hydra_python.datasets.tasks import task_id

ROOT = Path(__file__).resolve().parent


def main():
    """Compare physical clearance starts on fine and coarse reconstructions."""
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
    for variant, parent, start in (
        ("physical-clearance-020", "body-fine", 0.2),
        ("physical-clearance-025", "body-fine", 0.25),
        ("physical-clearance-coarse", "body-clearance-wide", 0.25),
    ):
        original = next(
            task for task in tasks if task["provenance"]["variant"] == parent
        )
        task = copy.deepcopy(original)
        places = task["hydra"]["frontend"]["traversability_places"]
        places["estimator"]["clearance_start_m"] = start
        places["sinks"][0]["path"] = str(
            ROOT / "surfaces" / (task["scene"]["scene_id"] + "-" + variant + ".csv")
        )
        task["provenance"].update(
            variant=variant,
            phase="physical-clearance",
            sources=sources,
            native_library_sha256=libraries,
            parent_task_id=original["task_id"],
            diagnosis="Synthetic 18 cm riser confirmed voxel-dependent body clearance rejects fine-map treads",
        )
        task["task_id"] = task_id(task)
        if not any(previous["task_id"] == task["task_id"] for previous in tasks):
            tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL", len(tasks))


if __name__ == "__main__":
    main()
