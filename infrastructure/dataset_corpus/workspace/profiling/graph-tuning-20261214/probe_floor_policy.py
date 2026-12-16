"""Check floor-bottom assignment without altering saved scores or active workers."""

import json

import hydra_python.evaluation.region_results as region_results
from references import ROOT


def _floor(height, bounds):
    candidates = [
        (-lower, floor)
        for floor, (lower, upper) in bounds.items()
        if lower - 0.2 <= height <= upper + 0.2
    ]
    return min(candidates)[1] if candidates else None


region_results._floor = _floor
rows = []
for path in (ROOT / "results").glob("*/study_metrics.json"):
    old = json.loads(path.read_text())
    if old["dataset"] not in ("mp3d", "hm3d") or old["split"] != "tuning":
        continue

    evaluation = region_results.RegionEvaluation(path.parent)
    scores, _ = evaluation.score()
    row = {
        "dataset": old["dataset"],
        "mode": old["semantics"],
        "variant": old["variant"],
        "f1": scores["hovsg_overlap"]["f1"],
        "cross_floor_regions": scores["cross_floor_regions"],
    }
    print(json.dumps(row), flush=True)
    rows.append(row)

(ROOT / "floor-policy-probe.json").write_text(json.dumps(rows, indent=2))
for variant in ["baseline", "coverage", "precision"]:
    values = [r["f1"] for r in rows if r["variant"] == variant]
    print("MEAN", variant, sum(values) / len(values), flush=True)
