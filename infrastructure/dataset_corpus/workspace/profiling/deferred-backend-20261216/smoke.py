"""Validate saved frontend graphs and one deferred backend pass on real inputs."""

import json
import sys
from pathlib import Path

from hydra_python.datasets.artifacts import load_result, validate_result
from hydra_python.datasets.backend import run_backend
from hydra_python.datasets.runner import run_task
from hydra_python.datasets.tasks import task_id
from hydra_python.evaluation.timing import collect_timing_info

ROOT = Path(__file__).resolve().parent


def main():
    """Run one bounded scene or its saved graph update in a fresh process."""
    index = int(sys.argv[1])
    task = json.loads((ROOT / "tasks.json").read_text())[index]
    task["task_id"] = task_id(task)
    frontend = ROOT / "frontend" / task["task_id"]
    if len(sys.argv) > 2:
        output = run_backend(frontend, ROOT / "backend")
        timing = collect_timing_info(output)
        assert len(timing["backend/region_clustering"]) == 1
    else:
        output = run_task(task, ROOT / "frontend", ROOT / "scratch")
        assert not (output / "backend").exists()
        timing = collect_timing_info(output)
        assert not any(name.startswith("backend/") for name in timing)
        assert len(timing["frontend/spin"]) == len(
            timing["active_window/extract_output"]
        )

    result = validate_result(output)
    graph = load_result(output)
    counts = {
        name: graph.get_layer(name).num_nodes()
        for name in ("OBJECTS", "PLACES", "ROOMS")
    }
    assert result["frames_processed"] == 100
    assert counts["PLACES"] > 0
    for room in graph.get_layer("ROOMS").nodes:
        heights = [
            graph.get_node(child).attributes.position[2] for child in room.children()
        ]
        if heights:
            assert max(heights) - min(heights) <= 0.75001

    row = {
        "profile": task["provenance"]["profile"],
        "directory": str(output),
        "counts": counts,
        **result,
    }
    print(json.dumps(row), flush=True)
    (ROOT / f"validation-{index}-{result['graph_stage']}.json").write_text(
        json.dumps(row, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
