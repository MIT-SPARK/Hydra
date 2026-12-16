"""Export place-specific overrides without unrelated object-tuning settings."""

import copy
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent


def _geometry(task):
    settings = task["hydra"]
    places = copy.deepcopy(settings["frontend"]["traversability_places"])
    places.pop("sinks")
    places["estimator"].setdefault("clearance_radius_m", 0.0)
    places["estimator"].setdefault("clearance_start_m", 0.2)
    return {
        "hydra": {
            "paths": ["khronos"],
            "active_window": {
                "min_output_separation": settings["active_window"][
                    "min_output_separation"
                ],
                "volumetric_map": settings["active_window"]["volumetric_map"],
            },
            "frontend": {"no_packet_collation": True, "traversability_places": places},
            "backend": {
                "update_functors": {
                    "places": settings["backend"]["update_functors"]["places"],
                    "regions": {"clustering": {"max_height_span_m": 0.75}},
                }
            },
        }
    }


def main():
    """Write point-support and body-clearance profiles as base-task overrides."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    profiles = (
        (
            "recommended-places.yaml",
            14,
            "Coverage-oriented point-support topology; radius is zero, not a robot-motion guarantee.\n# The slope limit 3.0 allows up to 42 cm diagonal rises at 10 cm map resolution.",
        ),
        (
            "coarse-connected-places.yaml",
            29,
            "Coarse body-clearance candidate; passed fresh S9 validation but regressed HM3D tuning connectivity.",
        ),
        (
            "fine-agent-places.yaml",
            33,
            "Rejected fine candidate; included for reproducibility, not recommended.",
        ),
    )
    for name, index, description in profiles:
        (ROOT / name).write_text(
            "# Merge these geometry overrides into an existing full task configuration.\n# "
            + description
            + "\n# Stair observation sweeps are separate frozen trajectories.\n"
            + yaml.safe_dump(_geometry(tasks[index]), sort_keys=False)
        )


if __name__ == "__main__":
    main()
