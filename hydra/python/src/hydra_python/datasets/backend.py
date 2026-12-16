"""Apply backend graph updates once to a completed frontend result."""

import copy
import hashlib
import json
import shutil
import tempfile
import time
from contextlib import nullcontext
from pathlib import Path

from hydra_python.datasets.artifacts import (
    graph_paths,
    publish,
    validate_result,
    write_json,
)
from hydra_python.datasets.tasks import task_id


def _digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run_backend(directory, output_root, config=None):
    """Publish one backend update pass, preserving the frontend result."""
    import hydra_python as hydra

    if hydra.BINDINGS_ERROR is not None:
        raise RuntimeError(
            "Hydra native Python bindings are required"
        ) from hydra.BINDINGS_ERROR

    directory = Path(directory).resolve()
    source = validate_result(directory)
    if source.get("graph_stage") != "frontend":
        raise ValueError("Backend processing requires a frontend-only result")

    backend = (
        copy.deepcopy(config)
        if config is not None
        else json.loads((directory / "backend_config.json").read_text())
    )
    backend.update(save_graph_mode="BINARY", save_mesh_mode="BINARY")
    task = json.loads((directory / "task.json").read_text())
    graph, mesh = graph_paths(directory)
    task["hydra"]["backend"] = backend
    task["provenance"] = {
        **task.get("provenance", {}),
        "frontend_task_id": source["task_id"],
        "frontend_graph_sha256": _digest(graph),
        "frontend_mesh_sha256": _digest(mesh),
    }
    task["task_id"] = task_id(task)
    output = Path(output_root).resolve() / task["task_id"]
    if output.exists():
        result = validate_result(output)
        if result["task_id"] != task["task_id"]:
            raise ValueError("Existing backend result has a different task ID")

        return output

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(
        prefix=".backend-", dir=output.parent
    ) as temporary:
        staging = Path(temporary) / "result"
        shutil.copytree(directory, staging)
        for name in ("timing", "timing_stats.csv"):
            path = staging / name
            if path.exists():
                path.rename(staging / ("frontend_" + name))

        settings = json.loads((directory / "pipeline.json").read_text())
        settings.update(backend=backend, log_path=str(staging))
        hydra.init_config_context(
            ["hydra", "--config-utilities-yaml", json.dumps(settings)]
        )
        context = hydra.RunContext()
        paths = settings.get("paths", [])
        plugins = (
            hydra.external_plugins(*paths, verbose=False) if paths else nullcontext()
        )
        started = time.monotonic()
        with plugins:
            hydra.run_graph_updates(graph, mesh, staging, context)

        write_json(staging / "task.json", task)
        write_json(staging / "backend_config.json", backend)
        write_json(
            staging / "result.json",
            {
                "status": "complete",
                "task_id": task["task_id"],
                "graph_stage": "backend",
                "frames_processed": source["frames_processed"],
                "frontend_duration_s": source["duration_s"],
                "duration_s": time.monotonic() - started,
                "frontend_result": str(directory),
            },
        )
        publish(staging, output)

    return output
