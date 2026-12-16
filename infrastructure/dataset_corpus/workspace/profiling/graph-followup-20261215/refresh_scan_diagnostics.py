"""Recompute early ScanNet diagnostics using the native object reference taxonomy."""

import json
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))

import diagnostics
import hydra_python as hydra
from adapters import study_reader
from hydra_python.datasets.types import SceneSpec
from hydra_python.evaluation.config import EvaluationConfig


def main():
    """Replay cached ScanNet masks without regenerating graphs or inference."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    for confidence in (0.25, 0.15, 0.10):
        subset = [
            task
            for task in tasks
            if task["scene"]["dataset"] == "scannet"
            and task["semantics"]["model"]["confidence_threshold"] == confidence
        ]
        completed = [
            task
            for task in subset
            if (ROOT / "results" / task["task_id"] / "study_metrics.json").exists()
        ]
        outdated = []
        for task in completed:
            path = ROOT / "results" / task["task_id"] / "detection_stages.json"
            if (
                json.loads(path.read_text()).get("taxonomy_source")
                != "Native per-object reference labels"
            ):
                outdated.append(path)

        if not outdated:
            continue

        task = subset[0]
        diagnostics.configure(task)
        reader = study_reader(SceneSpec(**task["scene"]))
        camera = reader.camera.config
        camera.min_range = 0.1
        camera.max_range = 5.0
        sensor = hydra.Camera(camera, "diagnostics")
        observer = diagnostics.DiagnosticObservations(
            camera, EvaluationConfig.model_validate(task["evaluation"])
        )
        predictor = diagnostics.DiagnosticPredictor(task["semantics"])
        for frame in reader:
            if not hydra.has_valid_measurements(sensor, frame.depth):
                continue

            predictor.predict(frame.rgb)
            observer.add(frame)

        reader.close()
        with tempfile.TemporaryDirectory(dir=ROOT / "scratch") as temporary:
            observer.save(Path(temporary))
            for path in outdated:
                shutil.copyfile(Path(temporary) / "detection_stages.json", path)

        print("REFRESHED", confidence, len(outdated), observer.frames, flush=True)


if __name__ == "__main__":
    main()
