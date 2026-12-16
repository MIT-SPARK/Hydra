"""Confirm parameter selection after the floor-metric correction."""

import json
from pathlib import Path

from references import ROOT

rows = [
    json.loads(path.read_text())
    for path in (ROOT / "results").glob("*/study_metrics.json")
]
scores = {}
for variant in ["baseline", "coverage", "precision"]:
    values = [
        row["regions"]["hovsg_overlap"]["f1"]
        for row in rows
        if row["split"] == "tuning"
        and row["variant"] == variant
        and row["dataset"] in ("mp3d", "hm3d")
    ]
    scores[variant] = sum(values) / len(values)

selection = json.loads((ROOT / "final-selection.json").read_text())
selection["corrected_region_scores"] = scores
selection["region_choice_after_correction"] = max(scores, key=scores.get)
selection["region_evaluation_commit"] = "f441a6e1"
assert selection["region_choice_after_correction"] == selection["regions"]
(ROOT / "final-selection.json").write_text(json.dumps(selection, indent=2))
print(json.dumps(scores, indent=2))
