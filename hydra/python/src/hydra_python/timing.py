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


def _duration_frame(results, pattern):
    _, pd, _ = _plotting()
    return pd.DataFrame(
        [
            {"Result": run, "Timer": name, "Elapsed time (s)": value}
            for run, timers in results.items()
            for name, values in timers.items()
            if re.match(pattern, name)
            for value in values[:, 1]
        ],
        columns=["Result", "Timer", "Elapsed time (s)"],
    )


def plot_durations(durations, keys):
    """Plot distributions for each requested timer pattern."""
    plt, _, sns = _plotting()
    figure, axes = plt.subplots(
        len(keys), 1, squeeze=False, figsize=(14, 6 * len(keys))
    )
    for axis, key in zip(axes[:, 0], keys):
        data = _duration_frame({"run": durations}, key)
        if not data.empty:
            sns.boxenplot(data=data, x="Timer", y="Elapsed time (s)", ax=axis)
            axis.tick_params(axis="x", labelrotation=30)

        axis.set_title(key)

    figure.tight_layout()
    plt.show()


def plot_trends(durations, keys):
    """Plot processing times against dataset time for each timer pattern."""
    plt, _, _ = _plotting()
    figure, axes = plt.subplots(
        len(keys), 1, squeeze=False, figsize=(14, 6 * len(keys))
    )
    for axis, key in zip(axes[:, 0], keys):
        for name, values in durations.items():
            if len(values) and re.match(key, name):
                axis.plot(values[:, 0] / 1e9, values[:, 1], label=name)

        axis.set(title=key, xlabel="Timestamp (s)", ylabel="Elapsed time (s)")
        if axis.lines:
            axis.legend()

    figure.tight_layout()
    plt.show()


def plot_comparison(results, keys, use_bars=False):
    """Compare processing-time distributions across runs."""
    plt, _, sns = _plotting()
    data = _duration_frame(results, "|".join(keys) if keys else ".*")
    figure, axis = plt.subplots(figsize=(14, 8))
    if not data.empty:
        plot = sns.barplot if use_bars else sns.boxenplot
        plot(data=data, x="Timer", y="Elapsed time (s)", hue="Result", ax=axis)
        axis.tick_params(axis="x", labelrotation=30)

    figure.tight_layout()
    plt.show()
