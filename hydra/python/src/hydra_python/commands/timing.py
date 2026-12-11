"""Inspect recorded processing times."""

from pathlib import Path

import typer
from typer.main import get_command

from hydra_python import timing
from hydra_python.evaluation.timing import collect_timing_info

app = typer.Typer(name="timing", help=__doc__, add_completion=False)


def read_timing(path):
    data = collect_timing_info(path)
    if not data:
        raise typer.BadParameter(f"No timing data in {path}")

    return data


@app.command()
def show(result_path: Path, key: list[str] = typer.Option(None, "--key", "-k")):
    """Print processing-time statistics."""
    timing.show_timing_info(read_timing(result_path), "|".join(key) if key else None)


@app.command()
def plot(
    result_path: Path,
    key: list[str] = typer.Option(["frontend.*", "backend.*"], "--key", "-k"),
):
    """Plot processing-time distributions."""
    timing.plot_durations(read_timing(result_path), key)


@app.command()
def timeline(
    result_path: Path,
    key: list[str] = typer.Option(["frontend.*", "backend.*"], "--key", "-k"),
):
    """Plot processing times against dataset time."""
    timing.plot_trends(read_timing(result_path), key)


@app.command()
def compare(
    results: list[Path],
    key: list[str] = typer.Option(["frontend/spin", "backend/update"], "--key", "-k"),
    use_bar: bool = False,
):
    """Compare processing-time distributions across runs."""
    timing.plot_comparison(
        {str(path): read_timing(path) for path in results}, key, use_bar
    )


cli = get_command(app)
