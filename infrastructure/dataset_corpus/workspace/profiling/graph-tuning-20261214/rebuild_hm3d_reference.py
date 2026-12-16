import json

from evaluate import evaluate
from references import ROOT, build_hm3d_reference

mapping = json.loads((ROOT / "category_mapping.json").read_text())
for name in ["00843-DYehNKdT76V", "00862-LT9Jq6dN3Ea"]:
    build_hm3d_reference(name, mapping)

for p in (ROOT / "results").glob("*/study_metrics.json"):
    d = json.loads(p.read_text())
    if d["dataset"] == "hm3d":
        result = evaluate(p.parent)
        print(
            "RESCORED",
            d["scene"],
            result["objects"]["aabb"]["0.25"]["visible"],
            flush=True,
        )
