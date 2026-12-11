"""Inspect recorded processing times."""

from pathlib import Path

import click

from hydra_python import timing
from hydra_python.evaluation.timing import collect_timing_info


def _read_timing(path):
    data = collect_timing_info(path)
    if not data:
        raise click.ClickException(f"No timing data in {path}")

    return data


@click.group(name="timing")
def cli():
    """Display processing-time statistics and plots."""


@cli.command()
@click.argument("result_path", type=click.Path(exists=True, path_type=Path))
@click.option("--key", "-k", "keys", multiple=True)
def show(result_path, keys):
    """Print processing-time statistics."""
    timing.show_timing_info(_read_timing(result_path), "|".join(keys) if keys else None)


@cli.command()
@click.argument("result_path", type=click.Path(exists=True, path_type=Path))
@click.option("--key", "-k", "keys", multiple=True, default=("frontend.*", "backend.*"))
def plot(result_path, keys):
    """Plot processing-time distributions."""
    timing.plot_durations(_read_timing(result_path), keys)


@cli.command()
@click.argument("result_path", type=click.Path(exists=True, path_type=Path))
@click.option("--key", "-k", "keys", multiple=True, default=("frontend.*", "backend.*"))
def timeline(result_path, keys):
    """Plot processing times against dataset time."""
    timing.plot_trends(_read_timing(result_path), keys)


@cli.command()
@click.argument(
    "results", nargs=-1, required=True, type=click.Path(exists=True, path_type=Path)
)
@click.option(
    "--key", "-k", "keys", multiple=True, default=("frontend/spin", "backend/update")
)
@click.option("--use-bar", is_flag=True)
def compare(results, keys, use_bar):
    """Compare processing-time distributions across runs."""
    timing.plot_comparison(
        {str(path): _read_timing(path) for path in results}, keys, use_bar
    )
