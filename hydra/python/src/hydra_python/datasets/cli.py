"""Dataset commands."""

import json
import signal
from dataclasses import asdict
from pathlib import Path

import click
import yaml

from hydra_python.datasets.readers import READERS, discover
from hydra_python.datasets.tasks import plan, read_task


@click.group(name="dataset")
def cli():
    """Run datasets and inspect saved scene graphs."""


@cli.command("discover")
@click.argument("dataset", type=click.Choice(list(READERS)))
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

    def interrupt(signum, _frame):
        raise InterruptedError(f"Worker interrupted by signal {signum}")

    signals = (signal.SIGTERM, signal.SIGUSR1)
    previous = {number: signal.signal(number, interrupt) for number in signals}
    try:
        click.echo(str(run_task(read_task(manifest, index), output, scratch)))
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)


@cli.command("validate")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
def validate_command(result):
    """Check the saved graph, mesh, and keyframes."""
    from hydra_python.datasets.artifacts import validate_result

    click.echo(json.dumps(validate_result(result), indent=2))


@cli.command("features")
@click.argument("result", type=click.Path(exists=True, path_type=Path))
@click.option("--model", required=True, type=click.Path(exists=True, path_type=Path))
@click.option("--output", "-o", required=True, type=click.Path(path_type=Path))
@click.option("--device", default="cuda:0", show_default=True)
def features_command(result, model, output, device):
    """Encode retained keyframes with a local SigLIP2 model snapshot."""
    from hydra_python.datasets.features import encode_keyframes

    encode_keyframes(result, model, output, device)
    click.echo(str(output))
