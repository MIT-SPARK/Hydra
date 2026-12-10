"""Read Hydra processing times and dataset-time update rates."""

from pathlib import Path

import numpy as np

DEFAULT_FOLDERS = ("frontend", "backend", "pgmo", "lcd", "topology", "timing")


def collect_timing_info(path):
    """Read legacy nested logs and current Hydra timing exports.

    Values have shape (N, 2): nanosecond timestamp, elapsed seconds.
    """
    result = {}
    for folder in DEFAULT_FOLDERS:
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

            with filename.open() as stream:
                next(stream, None)
                rows = [line for line in stream if line.strip()]

            if not rows:
                continue

            values = np.loadtxt(rows, delimiter=",", ndmin=2)
            if values.shape[1] != 2:
                raise ValueError(
                    f"Expected timestamp(ns),elapsed(s) columns in {filename}"
                )

            result[name] = values

    return result


def processing_rates(path, *, exclude_final_update=False):
    """Report dataset-time rates separately from wall-clock processing times.

    Set exclude_final_update for pipelines that flush a final graph at shutdown.
    Input rates always include every frame; counts include shutdown work.
    """
    result = {}
    timing = collect_timing_info(path)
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
