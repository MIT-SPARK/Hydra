"""Dataset commands."""

import json
import signal
from dataclasses import asdict
from enum import Enum
from pathlib import Path
from typing import Annotated

import click
import typer
import yaml
from typer.main import get_command

from hydra_python.datasets.readers import READERS, discover
from hydra_python.datasets.tasks import plan, read_task
from hydra_python.evaluation.config import TrajectoryConfig

_TRAJECTORY_DEFAULTS = TrajectoryConfig()
Dataset = Enum("Dataset", {name: name for name in [*READERS, "hm3d", "mp3d"]}, type=str)
InputPath = Annotated[Path, typer.Argument(exists=True)]


app = typer.Typer(
    name="dataset",
    help="Run datasets and inspect saved scene graphs.",
    add_completion=False,
)


@app.command("discover")
def discover_command(dataset: Dataset, root: InputPath):
    """Print one scene specification per line."""
    for scene in discover(dataset.value, root):
        click.echo(json.dumps(asdict(scene)))


@app.command("plan")
def plan_command(config: InputPath, output: Path = typer.Option(..., "--output", "-o")):
    """Write scene tasks from CONFIG to JSONL."""
    if output.exists():
        raise click.ClickException(f"Manifest already exists: {output}")

    tasks = [
        json.dumps(task, allow_nan=False)
        for task in plan(yaml.safe_load(config.read_text()))
    ]
    if not tasks:
        raise click.ClickException("No matching dataset tasks")

    with output.open("x") as stream:
        stream.write("\n".join(tasks) + "\n")

    click.echo(f"{len(tasks)} tasks: {output}")


@app.command("run")
def run_command(
    manifest: InputPath,
    index: int = typer.Option(..., min=0),
    output: Path = typer.Option(..., "--output", "-o"),
    scratch: Path | None = None,
):
    """Execute exactly one task; completed, validated tasks are skipped."""
    from hydra_python.datasets.runner import run_task

    def interrupt(signum, _frame):
        raise InterruptedError(f"Worker interrupted by signal {signum}")

    signals = (signal.SIGTERM, signal.SIGUSR1)
    previous = {number: signal.signal(number, interrupt) for number in signals}
    try:
        click.echo(str(run_task(read_task(manifest, index), output, scratch)))
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)


@app.command("validate")
def validate_command(result: InputPath):
    """Check the saved graph, mesh, and keyframes."""
    from hydra_python.datasets.artifacts import validate_result

    click.echo(json.dumps(validate_result(result), indent=2))


@app.command("evaluate-mp3d")
def evaluate_mp3d_command(result: Path, as_json: bool = typer.Option(False, "--json")):
    """Measure places, objects, and regions against MP3D annotations."""
    from hydra_python.evaluation.mp3d import evaluate_mp3d

    _show_evaluation(evaluate_mp3d(result), result / "metrics.json", as_json)


@app.command("evaluate-objects")
def evaluate_objects_command(
    result: InputPath, as_json: bool = typer.Option(False, "--json")
):
    """Compare saved MP3D or ScanNet objects with instance annotations."""
    from hydra_python.evaluation.object_results import evaluate_object_result

    _show_evaluation(
        evaluate_object_result(result), result / "object_metrics.json", as_json
    )


@app.command("evaluate-trajectory")
def evaluate_trajectory_command(
    result: InputPath,
    reference: Path = typer.Option(..., exists=True),
    agent: str = _TRAJECTORY_DEFAULTS.agent,
    alignment: str = _TRAJECTORY_DEFAULTS.alignment,
    max_time_diff_s: float = _TRAJECTORY_DEFAULTS.max_time_diff_s,
    as_json: bool = typer.Option(False, "--json"),
):
    """Compare graph agent poses with a timestamped reference CSV."""
    import spark_dsg

    from hydra_python.datasets.artifacts import write_json
    from hydra_python.evaluation.trajectory import (
        graph_trajectory,
        read_trajectory,
        trajectory_scores,
    )

    config = TrajectoryConfig(
        agent=agent, alignment=alignment, max_time_diff_s=max_time_diff_s
    )
    graph = spark_dsg.SceneGraph.load(result / "backend/dsg.sparkdsg")
    report = trajectory_scores(
        graph_trajectory(graph, config.agent), read_trajectory(reference), config
    )
    path = result / "trajectory_metrics.json"
    write_json(path, report)
    _show_evaluation(report, path, as_json)


def _show_evaluation(report, path, as_json):
    if as_json:
        click.echo(json.dumps(report, indent=2, allow_nan=False))
        return

    from hydra_python.evaluation.display import print_summary

    print_summary(report)
    click.echo(f"Report: {path}")


cli = get_command(app)
