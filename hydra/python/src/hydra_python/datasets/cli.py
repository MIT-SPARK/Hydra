"""Dataset commands."""

import json
import signal
from dataclasses import asdict
from pathlib import Path

import click
import yaml

from hydra_python.datasets.readers import READERS, discover
from hydra_python.datasets.tasks import plan, read_task
from hydra_python.evaluation.config import TrajectoryConfig

_TRAJECTORY_DEFAULTS = TrajectoryConfig()


def _show_evaluation(report, path, as_json):
    if as_json:
        click.echo(json.dumps(report, indent=2, allow_nan=False))
        return

    from hydra_python.evaluation.display import print_summary

    print_summary(report)
    click.echo(f"Report: {path}")


@click.group(name="dataset")
def cli():
    """Run datasets and inspect saved scene graphs."""


@cli.command("discover")
@click.argument("dataset", type=click.Choice([*READERS, "hm3d", "mp3d"]))
@click.argument("root", type=click.Path(exists=True, path_type=Path))
def discover_command(dataset, root):
    """Print one scene specification per line."""
    for scene in discover(dataset, root):
        click.echo(json.dumps(asdict(scene)))


@cli.command("plan")
@click.argument("config", type=click.Path(exists=True, path_type=Path))
@click.option("--output", "-o", required=True, type=click.Path(path_type=Path))
def plan_command(config, output):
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


@cli.command("run")
@click.argument("manifest", type=click.Path(exists=True, path_type=Path))
@click.option("--index", required=True, type=click.IntRange(min=0))
@click.option("--output", "-o", required=True, type=click.Path(path_type=Path))
@click.option("--scratch", type=click.Path(path_type=Path))
def run_command(manifest, index, output, scratch):
    """Execute exactly one task; completed, validated tasks are skipped."""
    from hydra_python.datasets.runner import run_task

    def _interrupt(signum, _frame):
        raise InterruptedError(f"Worker interrupted by signal {signum}")

    signals = (signal.SIGTERM, signal.SIGUSR1)
    previous = {number: signal.signal(number, _interrupt) for number in signals}
    try:
        click.echo(str(run_task(read_task(manifest, index), output, scratch)))
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)


@cli.command("backend")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option("--output", "-o", required=True, type=click.Path(path_type=Path))
@click.option("--config", type=click.Path(exists=True, path_type=Path))
def backend_command(result, output, config):
    """Apply backend graph updates once to a saved frontend RESULT."""
    from hydra_python.datasets.backend import run_backend

    settings = yaml.safe_load(config.read_text()) if config is not None else None
    click.echo(str(run_backend(result, output, settings)))


@cli.command("validate")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
def validate_command(result):
    """Check the saved graph, mesh, and keyframes."""
    from hydra_python.datasets.artifacts import validate_result

    click.echo(json.dumps(validate_result(result), indent=2))


@cli.command("evaluate-regions")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option(
    "--json", "as_json", is_flag=True, help="Print the complete report as JSON."
)
def evaluate_regions_command(result, as_json):
    """Compare saved HM3D or MP3D regions with room annotations."""
    from hydra_python.evaluation.region_results import evaluate_region_result

    _show_evaluation(
        evaluate_region_result(result), result / "region_metrics.json", as_json
    )


@cli.command("evaluate-mp3d")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option(
    "--json", "as_json", is_flag=True, help="Print the complete report as JSON."
)
def evaluate_mp3d_command(result, as_json):
    """Measure places, objects, and regions against MP3D annotations."""
    from hydra_python.evaluation.mp3d import evaluate_mp3d

    _show_evaluation(evaluate_mp3d(result), result / "metrics.json", as_json)


@cli.command("evaluate-objects")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option(
    "--json", "as_json", is_flag=True, help="Print the complete report as JSON."
)
def evaluate_objects_command(result, as_json):
    """Compare saved MP3D or ScanNet objects with instance annotations."""
    from hydra_python.evaluation.object_results import evaluate_object_result

    _show_evaluation(
        evaluate_object_result(result), result / "object_metrics.json", as_json
    )


@cli.command("evaluate-trajectory")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option(
    "--reference", required=True, type=click.Path(exists=True, path_type=Path)
)
@click.option("--agent", default=_TRAJECTORY_DEFAULTS.agent, show_default=True)
@click.option(
    "--alignment",
    type=click.Choice(["se3", "origin", "none"]),
    default=_TRAJECTORY_DEFAULTS.alignment,
    show_default=True,
)
@click.option(
    "--max-time-diff-s", default=_TRAJECTORY_DEFAULTS.max_time_diff_s, show_default=True
)
@click.option(
    "--json", "as_json", is_flag=True, help="Print the complete report as JSON."
)
def evaluate_trajectory_command(
    result, reference, agent, alignment, max_time_diff_s, as_json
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
    from hydra_python.datasets.artifacts import graph_paths

    graph_path, _ = graph_paths(result)
    graph = spark_dsg.SceneGraph.load(str(graph_path))
    report = trajectory_scores(
        graph_trajectory(graph, config.agent), read_trajectory(reference), config
    )
    path = result / "trajectory_metrics.json"
    write_json(path, report)
    _show_evaluation(report, path, as_json)
