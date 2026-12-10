"""Read Hydra processing times and dataset-time update rates."""

from pathlib import Path

import numpy as np

DEFAULT_FOLDERS = ("frontend", "backend", "pgmo", "lcd", "topology", "timing")


def collect_timing_info(path, include_stamps=False, default_folders=None):
    """Read legacy nested logs and current Hydra timing exports.

    Values have shape (N, 1), or (N, 2) with nanosecond timestamps first.
    """
    result = {}
    folders = DEFAULT_FOLDERS if default_folders is None else default_folders
    for folder in folders:
        for filename in sorted((Path(path) / folder).glob("*timing_raw.csv")):
            stem = filename.name.removesuffix("_timing_raw.csv")
            if folder == "timing":
                prefix = (
                    "active_window"
                    if stem.startswith("active_window_")
                    else stem.split("_", 1)[0]
                )
                name = prefix + "/" + stem[len(prefix) + 1 :]
            else:
                name = folder + "/" + stem

            values = np.loadtxt(filename, delimiter=",", skiprows=1, ndmin=2)
            if not values.size:
                continue

            result[name] = values if include_stamps else values[:, 1:2]

    return result


def compute_timing_statistics(timing_data, order):
    """Return mean and standard deviation in seconds, preserving requested order."""
    means = np.full((1, len(order)), np.nan)
    stddevs = np.full((1, len(order)), np.nan)
    for index, timer in enumerate(order):
        if timer not in timing_data:
            continue

        values = timing_data[timer][:, -1]
        means[0, index] = values.mean()
        stddevs[0, index] = values.std()

    return means, stddevs


def processing_rates(path, *, exclude_final_update=False):
    """Report dataset-time rates separately from wall-clock processing times.

    Set exclude_final_update for pipelines that flush a final graph at shutdown.
    Input rates always include every frame; counts include shutdown work.
    """
    result = {}
    timing = collect_timing_info(path, include_stamps=True)
    for name in (
        "active_window/all",
        "active_window/update_map",
        "frontend/spin",
        "backend/update",
    ):
        if name not in timing:
            continue

        values = timing[name]
        stamps = values[:, 0].astype(np.int64)
        gaps = np.diff(np.unique(stamps)) / 1e9
        all_max_hz = float(1 / gaps.min()) if len(gaps) else None
        if exclude_final_update and name in ("frontend/spin", "backend/update"):
            gaps = np.diff(np.unique(stamps[:-1])) / 1e9

        result[name] = {
            "count": len(values),
            "max_hz": float(1 / gaps.min()) if len(gaps) else None,
            "mean_hz": float(1 / gaps.mean()) if len(gaps) else None,
            "max_including_final_hz": all_max_hz,
            "mean_processing_s": float(values[:, 1].mean()),
        }

    return result
