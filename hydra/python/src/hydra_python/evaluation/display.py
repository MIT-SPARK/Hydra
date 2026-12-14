"""Rich summaries of scalar evaluation results."""

import pandas as pd
from rich.console import Console
from rich.table import Table


def print_summary(report, console=None):
    """Display metric groups while leaving per-object records in the JSON report."""
    selected = {
        name: value
        for name, value in report.items()
        if value is None or isinstance(value, (int, float))
    }
    selected.update(
        {name: report[name] for name in ("regions", "connectivity") if name in report}
    )
    regions = report.get("region_evaluation", report)
    if "hovsg_overlap" in regions:
        selected["hovsg_overlap"] = regions["hovsg_overlap"]

    if "gt_room_semantics" in regions:
        selected["gt_room_semantics"] = {
            name: value
            for name, value in regions["gt_room_semantics"].items()
            if name != "rooms"
        }

    objects = report.get("objects", {})
    selected["objects"] = {
        key: objects[key] for key in ("association", "all", "visible") if key in objects
    }
    selected["surfaces (m)"] = objects.get("surfaces", {}).get("macro", {})
    table = Table("Metric", "Value", title=report.get("scene", "Evaluation"))
    for name, value in pd.json_normalize(selected, sep=": ").iloc[0].items():
        text = (
            "—"
            if pd.isna(value)
            else format(value, ".4g")
            if isinstance(value, float)
            else str(value)
        )
        table.add_row(name, text)

    (console if console is not None else Console()).print(table)
