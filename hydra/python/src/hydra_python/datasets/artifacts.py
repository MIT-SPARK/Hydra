"""Saved dataset results."""

import json
import shutil
import tempfile
from pathlib import Path


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def graph_paths(directory):
    """Return the graph and mesh paths for the result's saved processing stage."""
    directory = Path(directory)
    result = json.loads((directory / "result.json").read_text())
    stage = result.get("graph_stage", "backend")
    if stage not in ("frontend", "backend"):
        raise ValueError(f"Unknown result graph stage: {stage}")

    return directory / stage / "dsg.sparkdsg", directory / stage / "mesh.ply"


def load_result(directory):
    """Load the saved graph and mesh for a completed processing stage."""
    import spark_dsg

    import hydra_python as hydra

    graph_path, mesh_path = graph_paths(directory)
    graph = spark_dsg.SceneGraph.load(str(graph_path))
    graph.mesh = hydra.load_mesh_ply(str(mesh_path))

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
