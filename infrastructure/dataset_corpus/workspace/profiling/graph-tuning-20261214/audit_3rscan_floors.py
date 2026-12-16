"""Check annotated floor heights in recordings with the largest camera-height spans."""

import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from references import ROOT, three_rscan_mesh


def _inspect(row):
    path = Path("/mnt/mirrors/3RSCAN") / row["scene"]
    mesh, labels, _, _ = three_rscan_mesh(path, {"floor": 2})
    points = np.asarray(mesh.vertices)[labels == 2]
    if not len(points):
        return {"scene": row["scene"], "floor_vertices": 0}

    quantiles = np.quantile(points[:, 2], [0.01, 0.05, 0.5, 0.95, 0.99])
    return {
        "scene": row["scene"],
        "floor_vertices": len(points),
        "camera_z_span_90_m": row["z_span_90_m"],
        "floor_z_quantiles": quantiles.tolist(),
        "floor_z_span_90_m": float(quantiles[3] - quantiles[1]),
    }


rows = json.loads((ROOT / "recording_inventory.json").read_text())
rows = sorted(
    (r for r in rows if r["dataset"] == "3rscan"), key=lambda r: -r["z_span_90_m"]
)
rows = [
    r
    for r in rows
    if Path("/mnt/mirrors/3RSCAN", r["scene"], "semseg.v2.json").exists()
][:50]
with ThreadPoolExecutor(max_workers=4) as pool:
    results = list(pool.map(_inspect, rows))

(ROOT / "3rscan-floor-audit.json").write_text(json.dumps(results, indent=2))
print("Audited", len(results), "annotated recordings", flush=True)
for row in sorted(results, key=lambda r: -r.get("floor_z_span_90_m", 0))[:8]:
    print(json.dumps(row), flush=True)
