"""Compare region-floor assignment with declared MP3D level elevations."""

import json
from collections import Counter

import numpy as np
from hydra_python.evaluation.region_results import RegionEvaluation
from references import ROOT

for path in (ROOT / "results").glob("*/study_metrics.json"):
    scores = json.loads(path.read_text())
    if (
        scores["scene"] != "1LXtFkjw3qL"
        or scores["variant"] != "multifloor"
        or scores["semantics"] != "annotations"
    ):
        continue

    evaluation = RegionEvaluation(path.parent)
    house = "/mnt/mirrors/mp3d/1LXtFkjw3qL/1LXtFkjw3qL.house"
    levels = [
        (int(parts[1]), float(parts[6]))
        for line in open(house)
        if (parts := line.split()) and parts[0] == "L"
    ]
    print("Room-derived level volumes", evaluation.floor_bounds)
    print("Declared elevations", levels)
    counts = Counter()
    for node, floor in zip(evaluation.nodes, evaluation.floors):
        z = node.attributes.position[2]
        distances = [(abs(z - height), level) for level, height in levels]
        distance, expected = min(distances)
        if distance < 0.2:
            counts[expected, floor] += 1

    print("Declared floor -> reported floor", counts, flush=True)
    break
