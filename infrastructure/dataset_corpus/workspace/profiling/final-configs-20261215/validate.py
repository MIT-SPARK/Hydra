"""Plan all final profiles and prepare short public-runner integration checks."""

import copy
import hashlib
import json
from pathlib import Path

import yaml
from hydra_python.datasets.tasks import plan, task_id

ROOT = Path(__file__).resolve().parent
CONFIGS = ROOT.parents[1] / "src/hydra/hydra/config/dataset_runs"


def main():
    """Validate uniform geometry and write immutable smoke tasks."""
    tasks = []
    geometry = None
    rows = []
    for path in sorted(CONFIGS.glob("*.yaml")):
        config = yaml.safe_load(path.read_text())
        hydra = config["hydra"]
        assert hydra["frontend"]["no_packet_collation"]
        assert hydra["frontend"]["max_input_queue_size"] == 5
        assert hydra["active_window"]["max_input_queue_size"] == 5
        current = {
            "places": hydra["frontend"]["traversability_places"],
            "map": hydra["active_window"]["volumetric_map"],
            "regions": hydra["backend"]["update_functors"]["regions"],
        }
        if geometry is None:
            geometry = current

        assert current == geometry
        mode = config["semantics"][0]["type"]
        assert hydra["active_window"]["tracker"]["preassociate_by_id"] == (
            mode == "annotations"
        )
        if mode == "yoloe":
            assert not config["datasets"][0]["options"].get("annotation_source")
            assert not config["datasets"][0]["options"].get("labels")

        planned = list(plan(config))
        assert len(planned) == 2
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        rows.append(
            {
                "path": str(path),
                "sha256": digest,
                "planned_scenes": [task["scene"]["scene_id"] for task in planned],
            }
        )
        task = copy.deepcopy(planned[0])
        task["scene"]["options"]["max_frames"] = 96
        task["provenance"] = {
            "config": str(path),
            "config_sha256": digest,
            "purpose": "Short native integration check, not a quality evaluation",
        }
        task["task_id"] = task_id(task)
        tasks.append(task)
        print(path.name, "PLANNED", len(planned), flush=True)

    manifest = ROOT / "smoke-tasks.jsonl"
    content = "".join(json.dumps(task) + "\n" for task in tasks)
    if manifest.exists():
        assert manifest.read_text().startswith(content)
    else:
        manifest.write_text(content)
    (ROOT / "config-verification.json").write_text(
        json.dumps({"uniform_places": True, "profiles": rows}, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
