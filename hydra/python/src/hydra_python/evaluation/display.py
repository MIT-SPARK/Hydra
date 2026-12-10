"""Small terminal summaries of evaluation reports."""

from rich.console import Console
from rich.table import Table


def print_summary(report, console=None):
    """Print selected metrics; full reports remain available as JSON."""
    console = console if console is not None else Console()
    table = Table("Metric", "Value", title=report.get("scene", "Evaluation"))
    rows = []
    if "objects" in report:
        objects = report["objects"]
        association = objects["association"]
        unit = " m" if association["method"] == "centroid" else " IoU"
        rows.append(
            (
                "Association",
                f"{association['method']} ({association['threshold']:g}{unit})",
            )
        )
        for population in ("all", "visible"):
            for key in (
                "precision",
                "recall",
                "f1",
                "mean_iou",
                "localization_error_m",
            ):
                rows.append((f"Objects {population}: {key}", objects[population][key]))

        for threshold, scores in objects.get("surfaces", {}).get("macro", {}).items():
            for metric, value in scores.items():
                rows.append((f"Surface {metric} at {threshold} m", value))

    for key in (
        "navmesh_coverage",
        "observed_coverage",
        "translation_rmse_m",
        "rotation_rmse_deg",
        "matched",
    ):
        if key in report:
            rows.append((key, report[key]))

    for group in ("regions", "connectivity"):
        rows.extend(
            (f"{group}: {key}", value) for key, value in report.get(group, {}).items()
        )

    for name, value in rows:
        text = (
            "—"
            if value is None
            else f"{value:.4g}"
            if isinstance(value, float)
            else str(value)
        )
        table.add_row(name, text)

    console.print(table)
