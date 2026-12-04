"""Saved dataset results."""

import json
import shutil
import tempfile
from pathlib import Path


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def load_result(directory):
    import spark_dsg

    import hydra_python as hydra

    directory = Path(directory)
    graph = spark_dsg.DynamicSceneGraph.load(str(directory / "backend/dsg.sparkdsg"))
    graph.mesh = hydra.load_mesh_ply(str(directory / "backend/mesh.ply"))

    return graph


def validate_result(directory):
    from hydra_python.image_store import check_store

    directory = Path(directory)
    result = json.loads((directory / "result.json").read_text())
    if result.get("status") != "complete" or not result.get("frames_processed"):
        raise ValueError("Result is incomplete or has no processed frames")

    graph = load_result(directory)
    if not graph.num_nodes():
        raise ValueError("Final graph has no nodes")

    if graph.mesh is None or not graph.mesh.num_vertices():
        raise ValueError("Final mesh is empty")

    checked = check_store(directory / "image_store", dsg=graph)
    if not checked["ok"]:
        raise ValueError(f"Invalid image store: {checked}")

    return result


def publish(staging, output):
    """Validate a copy before making it visible at its final path."""
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(
        prefix=f".{output.name}-", dir=output.parent
    ) as temporary:
        shutil.copytree(staging, temporary, dirs_exist_ok=True)
        validate_result(temporary)
        if output.exists():
            raise FileExistsError(output)

        Path(temporary).rename(output)
