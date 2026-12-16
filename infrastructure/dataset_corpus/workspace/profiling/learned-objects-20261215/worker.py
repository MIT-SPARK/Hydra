"""Run one logged object-debug task using the frozen dataset pipeline."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(ROOT.parent / "graph-followup-20261215"))
sys.path.insert(0, str(PILOT))

import diagnostics
import hydra_python.datasets.runner as runner
import hydra_python.evaluation.observations as observations
from adapters import study_reader
from evaluate import evaluate
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import read_task
from perception import AtomicEncoder, PerceptionPredictor, PerceptionReader


def main():
    """Generate native graphs, extraction histories, and comparable object metrics."""
    task = read_task(ROOT / "tasks.jsonl", int(sys.argv[1]))
    diagnostics.configure(task)
    runner.ImageEncoder = AtomicEncoder
    runner.YoloePredictor = diagnostics.DiagnosticPredictor
    runner.open_scene = study_reader
    if task["semantics"].get("preprocessing"):
        runner.YoloePredictor = PerceptionPredictor
        runner.open_scene = PerceptionReader
    observations.Observations = diagnostics.DiagnosticObservations
    directory = runner.run_task(task, ROOT / "results", ROOT / "scratch")
    validate_result(directory)
    metrics = evaluate(directory)
    print(
        "COMPLETE",
        task["provenance"]["variant"],
        metrics["objects"]["aabb"]["0.25"]["visible"],
        flush=True,
    )


if __name__ == "__main__":
    main()
