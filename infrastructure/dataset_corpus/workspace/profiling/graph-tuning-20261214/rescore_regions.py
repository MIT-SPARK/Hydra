"""Refresh region metrics after the floor-assignment correction."""

import json

from evaluate import study_fingerprint
from hydra_python.datasets.artifacts import write_json
from hydra_python.evaluation import evaluator_fingerprint
from hydra_python.evaluation.region_results import evaluate_region_result
from references import ROOT

for path in sorted((ROOT / "results").glob("*/study_metrics.json")):
    summary = json.loads(path.read_text())
    if summary["dataset"] in ("mp3d", "hm3d"):
        report = evaluate_region_result(path.parent)
        summary["regions"].update(report)
        native_path = path.parent / "metrics.json"
        if native_path.exists():
            native = json.loads(native_path.read_text())
            native["region_evaluation"] = report
            native["evaluator_sha256"] = evaluator_fingerprint()
            write_json(native_path, native)

    summary["study_version"] = 3
    summary["study_evaluator_sha256"] = study_fingerprint()
    write_json(path, summary)
    print(
        "RESCORED",
        summary["dataset"],
        summary["scene"],
        summary["semantics"],
        summary["variant"],
        flush=True,
    )
