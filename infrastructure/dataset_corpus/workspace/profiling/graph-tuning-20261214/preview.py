from report import ROOT, _floor_plot, _row

(ROOT / "plots").mkdir(exist_ok=True)
for p in (ROOT / "results").glob("*/study_metrics.json"):
    row = _row(p)
    if row["dataset"] == "mp3d":
        _floor_plot(row, row, "mp3d-baseline-preview")
        break
