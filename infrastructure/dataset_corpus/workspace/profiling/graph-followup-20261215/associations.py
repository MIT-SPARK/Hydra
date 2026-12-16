"""Compare category-aware and category-agnostic final object associations."""

import json
import sys
from dataclasses import asdict, replace
from pathlib import Path

sys.path.insert(
    0, str(Path(__file__).resolve().parent.parent / "graph-tuning-20261214")
)

from evaluate import _objects
from hydra_python.datasets.artifacts import load_result
from hydra_python.evaluation.config import CentroidAssociation, IoUAssociation
from hydra_python.evaluation.objects import graph_objects, match_objects, object_scores


def evaluate_associations(task, directory, metrics):
    """Score identical one-to-one policies with and without category constraints."""
    path = directory / "association_diagnostics.json"
    if path.exists():
        saved = json.loads(path.read_text())
        if saved.get("version") == 2:
            return saved

    visible = {row["reference_id"] for row in metrics["objects"]["visible_diagnostics"]}
    reference = [obj for obj in _objects(task) if obj.id in visible]
    graph = load_result(directory)
    predicted = graph_objects(graph)
    result = {"version": 2}
    for name, policy in (
        ("iou_0.25", IoUAssociation(threshold=0.25)),
        ("centroid_0.5m", CentroidAssociation(threshold=0.5)),
    ):
        result[name] = {}
        for label, predictions, targets in (
            ("category_aware", predicted, reference),
            (
                "category_agnostic",
                [replace(obj, label=0) for obj in predicted],
                [replace(obj, label=0) for obj in reference],
            ),
        ):
            matches = match_objects(predictions, targets, policy)
            result[name][label] = asdict(object_scores(predictions, targets, matches))

    if (
        result["iou_0.25"]["category_aware"]["matched"]
        != metrics["objects"]["aabb"]["0.25"]["visible"]["matched"]
    ):
        raise RuntimeError(
            "Independent association check does not reproduce native object matches"
        )

    path.write_text(json.dumps(result, indent=2))
    return result
