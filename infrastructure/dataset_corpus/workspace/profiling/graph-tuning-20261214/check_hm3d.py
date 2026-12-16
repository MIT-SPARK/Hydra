import json

import numpy as np
from evaluate import _objects
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.objects import graph_objects
from references import ROOT

for p in (ROOT / "results").glob("*/study_metrics.json"):
    d = json.loads(p.read_text())
    if d["dataset"] != "hm3d":
        continue
    t = json.loads((p.parent / "task.json").read_text())
    g = load_result(p.parent)
    pred = graph_objects(g)
    ref = _objects(t)
    print(d["objects"]["visible"], "ref", len(ref), "pred", len(pred))
    for o in pred[:8]:
        candidates = sorted(
            (
                np.linalg.norm(o.centroid - r.centroid),
                r.id,
                r.label,
                r.centroid.tolist(),
                r.box.tolist(),
            )
            for r in ref
            if r.label == o.label
        )
        print("pred", o.label, o.centroid, o.box.tolist(), "near", candidates[:1])
    rows = json.loads(
        (ROOT / (t["scene"]["scene_id"] + ".reference.json")).read_text()
    )["objects"]
    print("sample", rows[:3])
    break
