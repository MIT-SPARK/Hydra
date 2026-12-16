"""Generate native places on frozen inputs and evaluate physical support."""

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
sys.path.insert(0, str(ROOT.parent / "graph-followup-20261215"))
sys.path.insert(0, str(ROOT.parent / "learned-objects-20261215"))

import hydra_python.datasets.runner as runner
from adapters import CachedPredictor, study_reader
from evaluate import evaluate
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import read_task
from hydra_python.evaluation.timing import collect_timing_info, processing_rates
from perception import AtomicEncoder


def main():
    """Run a single controlled scene with native completion checks."""
    task = read_task(ROOT / "tasks.jsonl", int(sys.argv[1]))
    for name, digest in task["provenance"].get("native_library_sha256", {}).items():
        library = Path("install/" + name + "/lib/lib" + name + ".so")
        assert hashlib.sha256(library.read_bytes()).hexdigest() == digest

    runner.ImageEncoder = AtomicEncoder
    runner.YoloePredictor = CachedPredictor
    runner.open_scene = study_reader
    directory = runner.run_task(task, ROOT / "results", ROOT / "scratch")
    result = validate_result(directory)
    assert (
        processing_rates(directory)["active_window/all"]["count"]
        == result["frames_processed"]
    )
    if task["hydra"]["frontend"].get("no_packet_collation"):
        timing = collect_timing_info(directory)
        assert len(timing["frontend/spin"]) == len(
            timing["active_window/extract_output"]
        )

    summary = evaluate(directory)
    print(
        "COMPLETE",
        task["scene"]["scene_id"],
        task["provenance"]["variant"],
        summary["places"],
        flush=True,
    )


if __name__ == "__main__":
    main()
