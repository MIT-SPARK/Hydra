"""Generate and evaluate one frozen pilot task through the dataset runner."""

import json
import sys

import hydra_python.datasets.runner as runner
from adapters import CachedEncoder, CachedPredictor, study_reader
from evaluate import evaluate
from hydra_python.datasets.artifacts import load_result, validate_result, write_json
from hydra_python.datasets.tasks import read_task
from hydra_python.evaluation.timing import processing_rates
from references import ROOT

runner.ImageEncoder = CachedEncoder
runner.YoloePredictor = CachedPredictor
runner.open_scene = study_reader
index = int(sys.argv[1])
task = read_task(ROOT / "tasks.jsonl", index)
destination = ROOT / "results" / task["task_id"]
if not destination.exists():
    build = json.loads((ROOT / "build_revision.json").read_text())
    for component in ["hydra", "khronos", "spark_dsg", "semantic_inference"]:
        if task["provenance"]["sources"][component] != build["sources"][component]:
            raise RuntimeError(
                f"Rebuild {component} at the task's frozen source revision before generation"
            )

directory = runner.run_task(task, ROOT / "results", ROOT / "scratch")
result = validate_result(directory)
expected = task["provenance"]["expected_frames"]
rates = processing_rates(directory)
if rates["active_window/all"]["count"] != result["frames_processed"]:
    raise ValueError("The active window did not process every accepted frame")

if expected is not None:
    print(
        "INPUT_ROUTE_FRAMES",
        expected,
        "VALID_PROCESSED",
        result["frames_processed"],
        flush=True,
    )

limit = task["hydra"]["backend"]["update_functors"]["regions"]["clustering"].get(
    "max_height_span_m"
)
if limit is not None:
    graph = load_result(directory)
    heights = {}
    for node in graph.get_layer("PLACES").nodes:
        parent = node.get_parent()
        if parent is not None:
            heights.setdefault(parent, []).append(float(node.attributes.position[2]))

    if not heights:
        raise RuntimeError("The height-constrained run produced no assigned regions")

    spans = {
        str(parent): max(values) - min(values) for parent, values in heights.items()
    }
    maximum = max(spans.values())
    if maximum > limit + 1.0e-4:
        raise RuntimeError(
            f"Region height span {maximum} exceeds configured limit {limit}"
        )

    write_json(
        directory / "height_validation.json",
        {
            "configured_limit_m": limit,
            "maximum_region_span_m": maximum,
            "regions_checked": len(spans),
            "region_spans_m": spans,
        },
    )
    print("HEIGHT_CONSTRAINT_VERIFIED", limit, maximum, len(spans), flush=True)

summary = evaluate(directory)
print(
    "STUDY_COMPLETE",
    summary["dataset"],
    summary["scene"],
    summary["semantics"],
    summary["variant"],
    "frames",
    summary["frames"],
    "places",
    summary["places"]["nodes"],
    "coverage",
    summary["places"]["reference_coverage"],
    flush=True,
)
