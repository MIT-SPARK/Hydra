"""Run each final profile through the standard dataset runner in isolation."""

import hashlib
import json
import subprocess
import sys
from pathlib import Path

from hydra_python.datasets.artifacts import load_result, validate_result
from hydra_python.datasets.readers.three_rscan import ThreeRScanReader
from hydra_python.datasets.runner import run_task
from hydra_python.datasets.types import SceneSpec
from hydra_python.evaluation.timing import collect_timing_info

ROOT = Path(__file__).resolve().parent


def _usable_frames(task):
    import hydra_python as hydra

    options = {**task["scene"]["options"], "annotation_source": "images"}
    reader = ThreeRScanReader(SceneSpec(**{**task["scene"], "options": options}))
    try:
        calibration = reader.camera.config
        calibration.min_range = options.get("min_range_m", 0.1)
        calibration.max_range = options.get("max_range_m", 5.0)
        sensor = hydra.Camera(calibration, "frame-count-check")
        return sum(
            hydra.has_valid_measurements(sensor, frame.depth) for frame in reader
        )
    finally:
        reader.close()


def main():
    """Check startup, inference, backpressure, saving and native artifacts."""
    tasks = [
        json.loads(line)
        for line in (ROOT / "smoke-tasks.jsonl").read_text().splitlines()
    ]
    if len(sys.argv) > 1:
        task = tasks[int(sys.argv[1])]
        run_task(task, ROOT / "smoke-results", ROOT / "scratch")
        return

    rows = []
    accepted = {}
    for index, task in enumerate(tasks):
        name = Path(task["provenance"]["config"]).stem
        if task["provenance"].get("require_regions"):
            name += "-regions"
        directory = ROOT / "smoke-results" / task["task_id"]
        print("START", name, flush=True)
        if not (directory / "result.json").exists():
            with (ROOT / (name + ".log")).open("w") as log:
                subprocess.run(
                    [sys.executable, str(Path(__file__)), str(index)],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    check=True,
                )

        result = validate_result(directory)
        assert json.loads((directory / "task.json").read_text()) == task
        assert (
            hashlib.sha256(Path(task["provenance"]["config"]).read_bytes()).hexdigest()
            == task["provenance"]["config_sha256"]
        )
        pipeline = json.loads((directory / "pipeline.json").read_text())
        assert pipeline["frontend"]["max_input_queue_size"] == 5
        assert pipeline["frontend"]["no_packet_collation"]
        assert pipeline["active_window"]["max_input_queue_size"] == 5
        timing = collect_timing_info(directory)
        expected = task["scene"]["options"].get("max_frames")
        if expected is None:
            scene = task["scene"]["scene_id"]
            if scene not in accepted:
                accepted[scene] = _usable_frames(task)

            expected = accepted[scene]
            (ROOT / "frame-count-validation.json").write_text(
                json.dumps(
                    {
                        "independently_counted_usable_frames": accepted,
                        "note": "Full-region task provenance inherited a stale 302-frame hint; this independent reader/depth check supersedes that validation hint without changing generation inputs.",
                    },
                    indent=2,
                )
                + "\n"
            )

        assert (
            len(timing["active_window/all"]) == result["frames_processed"] == expected
        )
        assert len(timing["frontend/spin"]) == len(
            timing["active_window/extract_output"]
        )
        graph = load_result(directory)
        places = graph.get_layer("PLACES").num_nodes()
        assert places > 0
        if task["provenance"].get("require_regions"):
            assert graph.get_layer("ROOMS").num_nodes() > 0
        assert graph.get_layer("OBJECTS").num_nodes() > 0
        for room in graph.get_layer("ROOMS").nodes:
            heights = [
                graph.get_node(child).attributes.position[2]
                for child in room.children()
            ]
            if heights:
                assert max(heights) - min(heights) <= 0.75001

        row = {
            "profile": name,
            "task_id": task["task_id"],
            "frames": result["frames_processed"],
            "places": places,
            "objects": graph.get_layer("OBJECTS").num_nodes(),
            "regions": graph.get_layer("ROOMS").num_nodes(),
            "map_packets": len(timing["active_window/extract_output"]),
            "frontend_packets": len(timing["frontend/spin"]),
        }
        rows.append(row)
        (ROOT / "smoke-verification.json").write_text(json.dumps(rows, indent=2) + "\n")
        print("PASS", row, flush=True)


if __name__ == "__main__":
    main()
