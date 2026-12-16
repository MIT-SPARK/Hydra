"""Write the complete eight-scene pilot selection with floor evidence."""

import json

from evaluate import _floor_levels, _floor_points
from references import ROOT

rows = []
seen = set()
for line in (ROOT / "tasks.jsonl").read_text().splitlines():
    task = json.loads(line)
    if task["provenance"]["variant"] != "baseline":
        continue

    key = task["scene"]["dataset"], task["scene"]["scene_id"]
    if key in seen:
        continue

    seen.add(key)
    levels = _floor_levels(task, _floor_points(task))
    rows.append(
        {
            "dataset": key[0],
            "scene": key[1],
            "split": task["provenance"]["split"],
            "floor_elevations_m": levels,
            "multi_floor": len(levels) > 1,
            "annotation_input": "Projected native mesh vertices within 7.5 cm"
            if key[0] == "3rscan"
            else "Native dataset annotations",
        }
    )

assert len(rows) == 8
(ROOT / "pilot_selection.json").write_text(json.dumps(rows, indent=2))
print("Pilot selection", len(rows))
