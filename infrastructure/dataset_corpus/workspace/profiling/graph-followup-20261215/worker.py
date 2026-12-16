"""Run a frozen follow-up task with cached perception and stage diagnostics."""

import fcntl
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))

import diagnostics
import hydra_python.datasets.runner as runner
import hydra_python.evaluation.observations as observations
from adapters import CachedEncoder, study_reader
from evaluate import evaluate
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import read_task
from hydra_python.evaluation.timing import processing_rates


def main():
    """Generate and evaluate a task while preserving native failure codes."""
    task = read_task(ROOT / "tasks.jsonl", int(sys.argv[1]))
    build = json.loads((PILOT / "build_revision.json").read_text())
    if task["provenance"]["sources"] != build["sources"]:
        raise RuntimeError("Build provenance changed after task preparation")

    destination = ROOT / "results" / task["task_id"]
    if (destination / "study_metrics.json").exists():
        validate_result(destination)
        print("REUSE", task["task_id"], flush=True)
        return

    diagnostics.configure(task)
    runner.ImageEncoder = CachedEncoder
    runner.YoloePredictor = diagnostics.DiagnosticPredictor
    runner.open_scene = study_reader
    observations.Observations = diagnostics.DiagnosticObservations
    directory = runner.run_task(task, ROOT / "results", ROOT / "scratch")
    result = validate_result(directory)
    timing = processing_rates(directory)
    if timing["active_window/all"]["count"] != result["frames_processed"]:
        raise RuntimeError("Accepted input count differs from processed frames")

    summary = evaluate(directory)
    print(
        "COMPLETE",
        task["scene"]["dataset"],
        task["provenance"]["variant"],
        summary["objects"]["aabb"]["0.25"]["visible"],
        flush=True,
    )


if __name__ == "__main__":
    with (ROOT / "logs" / (sys.argv[1] + ".lock")).open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        main()
