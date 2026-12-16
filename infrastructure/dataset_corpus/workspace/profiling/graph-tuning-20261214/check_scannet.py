import json

from evaluate import _objects
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.objects import graph_objects
from references import ROOT

for p in (ROOT / "results").glob("*/study_metrics.json"):
    d = json.loads(p.read_text())
    if d["dataset"] != "scannet":
        continue
    t = json.loads((p.parent / "task.json").read_text())
    g = load_result(p.parent)
    print("REF", [(o.id, o.label, o.box.tolist()) for o in _objects(t)])
    print("PRED", [(o.id, o.label, o.box.tolist()) for o in graph_objects(g)])
    print("F1", d["objects"]["visible"])
