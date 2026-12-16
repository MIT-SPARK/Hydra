from report import ROOT, _floor_plot, _row

for path in (ROOT / "results").glob("*/study_metrics.json"):
    row = _row(path)
    if row["scene"] == "00d42bed-778d-2ac6-86a7-0e0e5f5f5660":
        _floor_plot(row, row, "3rscan-bedroom-baseline-preview")
        break
