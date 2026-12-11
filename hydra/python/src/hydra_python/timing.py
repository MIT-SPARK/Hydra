"""Terminal tables and plots for the canonical evaluation timing data."""

import re


def show_timing_info(data, key_regex=None):
    """Display processing-time distributions in milliseconds."""
    from rich.console import Console
    from rich.table import Table

    table = Table("Timer", "Mean (ms)", "Std (ms)", "Min (ms)", "Max (ms)")
    for name, samples in sorted(data.items()):
        if not len(samples) or (key_regex and not re.match(key_regex, name)):
            continue

        values = samples[:, 1] * 1000
        stats = (values.mean(), values.std(), values.min(), values.max())
        table.add_row(name, *(f"{value:.3f}" for value in stats))

    Console().print(table)


def _plotting():
    try:
        import matplotlib.pyplot as plt
        import pandas as pd
        import seaborn as sns
    except ImportError as error:
        raise ImportError("Timing plots require hydra_python[plot]") from error

    return plt, pd, sns


def _duration_frame(results, patterns):
    _, pd, _ = _plotting()
    return pd.DataFrame(
        [
            (run, name, pattern, stamp / 1e9, elapsed)
            for run, timers in results.items()
            for name, values in timers.items()
            for pattern in patterns
            if re.match(pattern, name)
            for stamp, elapsed in values
        ],
        columns=["Result", "Timer", "Pattern", "Timestamp (s)", "Elapsed time (s)"],
    )


def plot_durations(durations, keys):
    """Plot processing-time distributions grouped by timer pattern."""
    plt, _, sns = _plotting()
    data = _duration_frame({"run": durations}, keys)
    if not data.empty:
        sns.catplot(
            data=data, x="Timer", y="Elapsed time (s)", col="Pattern", kind="boxen"
        ).tick_params(axis="x", labelrotation=30)
        plt.show()


def plot_trends(durations, keys):
    """Plot processing times against dataset time."""
    plt, _, sns = _plotting()
    data = _duration_frame({"run": durations}, keys)
    if not data.empty:
        sns.relplot(
            data=data,
            x="Timestamp (s)",
            y="Elapsed time (s)",
            hue="Timer",
            col="Pattern",
            kind="line",
            estimator=None,
        )
        plt.show()


def plot_comparison(results, keys, use_bars=False):
    """Compare processing-time distributions across runs."""
    plt, _, sns = _plotting()
    data = _duration_frame(results, ["|".join(keys)] if keys else [".*"])
    if not data.empty:
        sns.catplot(
            data=data,
            x="Timer",
            y="Elapsed time (s)",
            hue="Result",
            kind="bar" if use_bars else "boxen",
            legend_out=False,
        ).tick_params(axis="x", labelrotation=30)
        plt.show()
