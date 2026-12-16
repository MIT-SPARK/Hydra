"""Read-only terminal panes for corpus progress and resource admission limits."""

import json
import os
import shutil
import sqlite3
import subprocess
import time
from contextlib import closing
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

import click
from corpus import ROOT
from resource_limits import LIMITS
from rich import box
from rich.console import Console, Group
from rich.live import Live
from rich.table import Table
from rich.text import Text


def _load(path, default=None):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def _elapsed(stamp):
    seconds = max(
        0,
        int(
            (datetime.now(timezone.utc) - datetime.fromisoformat(stamp)).total_seconds()
        ),
    )
    return f"{seconds // 3600:02d}:{seconds % 3600 // 60:02d}:{seconds % 60:02d}"


def _progress_data():
    data = _load(ROOT / "progress.json")
    if data is None:
        raise click.ClickException("No progress snapshot is available")

    try:
        with closing(
            sqlite3.connect(
                f"file:{ROOT / 'jobs.sqlite3'}?mode=ro", uri=True, timeout=3
            )
        ) as connection:
            connection.row_factory = sqlite3.Row
            data["scene_counts"] = [
                dict(row)
                for row in connection.execute(
                    "SELECT mode,dataset,status,COUNT(*) AS scenes FROM jobs GROUP BY mode,dataset,status"
                )
            ]
            data["running"] = [
                dict(row)
                for row in connection.execute(
                    "SELECT id,dataset,scene_id,mode,gpu,started FROM jobs WHERE status='running'"
                )
            ]
            data["validated_graphs"] = connection.execute(
                "SELECT COALESCE(SUM(json_array_length(summary,'$.outputs')),0) FROM jobs WHERE summary IS NOT NULL"
            ).fetchone()[0]
    except sqlite3.Error as error:
        raise click.ClickException(
            "Cannot read the job ledger: " + str(error)
        ) from error

    for row in data["running"]:
        row["progress"] = _load(ROOT / "jobs" / row["id"] / "progress.json", {})
        row["role"] = "primary"
        for gpu in (0, 1):
            extra = _load(ROOT / f"extra-worker-progress-{gpu}.json", {})
            if extra.get("state") == "running" and extra.get("job_id") == row["id"]:
                row["role"] = "extra GT"

    return data


def _resource_data():
    memory = {
        line.split(":")[0]: int(line.split()[1]) * 1024
        for line in Path("/proc/meminfo").read_text().splitlines()
        if line.startswith(("MemTotal:", "MemAvailable:", "SwapTotal:", "SwapFree:"))
    }
    progress = _progress_data()
    data = {
        "updated": datetime.now(timezone.utc).isoformat(),
        "memory": memory,
        "load_average": list(os.getloadavg()),
        "terminal_cpu_affinity": len(os.sched_getaffinity(0)),
        "host_logical_cpus": sum(
            line.startswith("cpu")
            for line in Path("/proc/stat").read_text().splitlines()
        )
        - 1,
        "disk_free_bytes": shutil.disk_usage(ROOT).free,
        "limits": asdict(LIMITS),
        "running": progress["running"],
        "gpus": [],
        "gpu_error": None,
    }
    try:
        result = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=index,memory.total,memory.used,memory.free,utilization.gpu",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            check=True,
            timeout=3,
        )
        for line in result.stdout.splitlines():
            values = [int(value.strip()) for value in line.split(",")]
            data["gpus"].append(
                dict(
                    zip(
                        (
                            "index",
                            "total_mib",
                            "used_mib",
                            "free_mib",
                            "utilization_percent",
                        ),
                        values,
                    )
                )
            )
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        data["gpu_error"] = str(error)

    return data


def _progress_panel(data):
    age = max(
        0,
        int(
            (
                datetime.now(timezone.utc) - datetime.fromisoformat(data["updated"])
            ).total_seconds()
        ),
    )
    heading = Text(
        f"Scene graphs | {data['phase']} | {data['validated_graphs']} validated graphs",
        style="bold",
    )
    heartbeat = Text(
        f"Controller: {data['updated'][:19]} UTC ({age}s ago)",
        style="red" if age > 30 else "dim",
    )
    table = Table(box=box.SIMPLE, expand=True, padding=(0, 1))
    for name in (
        "Dataset",
        "GT done/total",
        "Learned done/total",
        "Run",
        "Fail/blocked",
    ):
        table.add_column(name, justify="left" if name == "Dataset" else "right")

    for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
        rows = [row for row in data["scene_counts"] if row["dataset"] == dataset]
        values = []
        for mode in ("annotations", "learned"):
            subset = [row for row in rows if row["mode"] == mode]
            done = sum(row["scenes"] for row in subset if row["status"] == "complete")
            values.append(f"{done:,}/{sum(row['scenes'] for row in subset):,}")

        counts = {
            status: sum(row["scenes"] for row in rows if row["status"] == status)
            for status in ("running", "failed", "blocked_input")
        }
        table.add_row(
            dataset,
            *values,
            str(counts["running"]),
            f"{counts['failed']}/{counts['blocked_input']}",
        )

    workers = Table(title="Active workers", box=box.SIMPLE, expand=True)
    workers.add_column("GPU", width=3, min_width=3, no_wrap=True)
    workers.add_column("Role", width=8, min_width=8, no_wrap=True)
    workers.add_column("Dataset", width=7, min_width=7, no_wrap=True)
    workers.add_column(
        "Scene", ratio=1, min_width=10, overflow="ellipsis", no_wrap=True
    )
    workers.add_column("Encoded*", width=8, min_width=8, justify="right", no_wrap=True)
    workers.add_column("Elapsed", width=8, min_width=8, no_wrap=True)

    for row in sorted(data["running"], key=lambda item: (item["gpu"], item["role"])):
        workers.add_row(
            str(row["gpu"]),
            row["role"],
            row["dataset"],
            row["scene_id"],
            str(row["progress"].get("frames_encoded", "planning")),
            _elapsed(row["started"]),
        )

    return Group(
        heading,
        heartbeat,
        table,
        workers,
        Text(
            "* Encoded frames in current component; reported every 100 frames.",
            style="dim",
        ),
        Text("Ctrl-C exits this pane; workers continue.", style="dim"),
    )


def _resource_panel(data):
    gib = 1024**3
    memory = data["memory"]
    header = Text("Scene graphs | resources and admission limits", style="bold")
    usage = Text(
        f"RAM available: {memory['MemAvailable'] / gib:.1f}/{memory['MemTotal'] / gib:.1f} GiB | Swap used: {(memory['SwapTotal'] - memory['SwapFree']) / gib:.1f} GiB\nDisk free: {data['disk_free_bytes'] / gib:.1f} GiB | Host load: "
        + "/".join(f"{value:.2f}" for value in data["load_average"])
        + f"\nHost CPUs: {data['host_logical_cpus']} | This pane's CPU affinity: {data['terminal_cpu_affinity']}"
    )
    gpus = Table(title="GPU usage", box=box.SIMPLE, expand=True)
    for name in ("GPU", "Workers", "VRAM used/total", "Free", "Util"):
        gpus.add_column(name)

    for gpu in data["gpus"]:
        count = sum(row["gpu"] == gpu["index"] for row in data["running"])
        gpus.add_row(
            str(gpu["index"]),
            f"{count}/{LIMITS.workers_per_gpu}",
            f"{gpu['used_mib']:,}/{gpu['total_mib']:,} MiB",
            f"{gpu['free_mib']:,} MiB",
            f"{gpu['utilization_percent']}%",
        )

    limits = Table(title="Extra GT admission thresholds", box=box.SIMPLE, expand=True)
    limits.add_column("Limit")
    limits.add_column("Setting")
    limits.add_row(
        "Concurrent GT / learned workers",
        f"up to {LIMITS.gt_workers} / {LIMITS.learned_workers}",
    )
    limits.add_row("Per GPU", "up to 2; at most 1 Habitat")
    limits.add_row("Extra slots", "GT ScanNet / 3RScan only")
    limits.add_row(
        "Free GPU memory / available RAM",
        f">= {LIMITS.minimum_gpu_free_mib:,} MiB / >= {LIMITS.minimum_ram_available_gib} GiB",
    )
    limits.add_row(
        "Host load (1 min) / disk free",
        f"<= {LIMITS.maximum_load_average:g} / >= {LIMITS.minimum_disk_free_gib} GiB",
    )
    limits.add_row(
        "Primary warm-up", f">= {LIMITS.minimum_primary_frames} encoded frames"
    )
    parts = [header, usage, gpus]
    if data["gpu_error"]:
        parts.append(
            Text(
                "NVIDIA metrics unavailable; use --json for the query error.",
                style="yellow",
            )
        )

    return Group(
        *parts,
        limits,
        Text(
            "Admission checks apply before starting work; active graphs finish normally.\nCtrl-C exits this pane; workers continue.",
            style="dim",
        ),
    )


def _display(kind, watch, interval, as_json):
    load = _progress_data if kind == "progress" else _resource_data
    render = _progress_panel if kind == "progress" else _resource_panel
    if as_json:
        click.echo(json.dumps(load(), indent=2))
        return

    console = Console()
    if not watch:
        console.print(render(load()))
        return

    if not console.is_terminal:
        raise click.ClickException(
            "Watch mode requires a terminal; omit --watch for a snapshot"
        )

    try:
        with Live(
            render(load()), console=console, screen=True, auto_refresh=False
        ) as live:
            while True:
                time.sleep(interval)
                live.update(render(load()), refresh=True)
    except KeyboardInterrupt:
        return


@click.group(invoke_without_command=True)
@click.pass_context
def main(context):
    """View progress or resource limits; default is a progress snapshot."""
    if context.invoked_subcommand is None:
        _display("progress", False, 5, False)


@main.command()
@click.option(
    "--watch", "-w", is_flag=True, help="Refresh in this terminal until Ctrl-C."
)
@click.option(
    "--interval", "-n", type=click.FloatRange(min=1), default=5, show_default=True
)
@click.option(
    "--json", "as_json", is_flag=True, help="Print a machine-readable snapshot."
)
def progress(watch, interval, as_json):
    """Show scene completion, failures and active workers."""
    _display("progress", watch, interval, as_json)


@main.command()
@click.option(
    "--watch", "-w", is_flag=True, help="Refresh in this terminal until Ctrl-C."
)
@click.option(
    "--interval", "-n", type=click.FloatRange(min=1), default=5, show_default=True
)
@click.option(
    "--json", "as_json", is_flag=True, help="Print a machine-readable snapshot."
)
def resources(watch, interval, as_json):
    """Show resource usage and admission limits."""
    _display("resources", watch, interval, as_json)


if __name__ == "__main__":
    main(prog_name="graph-status")
