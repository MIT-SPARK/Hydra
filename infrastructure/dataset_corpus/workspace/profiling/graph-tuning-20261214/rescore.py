"""Refresh completed metrics after reference checks, without rerunning reconstruction."""

import json
import sys

from evaluate import evaluate
from references import ROOT

kinds = set(sys.argv[1:])
for path in sorted((ROOT / "results").glob("*/study_metrics.json")):
    old = json.loads(path.read_text())
    if kinds and old["dataset"] not in kinds:
        continue

    result = evaluate(path.parent)
    print(
        "RESCORED",
        result["dataset"],
        result["scene"],
        result["semantics"],
        result["variant"],
        result["places"]["reference_coverage"],
        result["places"]["footprint_precision"],
        flush=True,
    )
