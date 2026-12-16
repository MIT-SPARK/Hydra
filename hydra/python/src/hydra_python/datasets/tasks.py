"""Plan dataset scenes."""

import hashlib
import json
from dataclasses import asdict
from itertools import islice
from pathlib import Path

import yaml

from hydra_python.datasets.readers import discover
from hydra_python.evaluation.config import EvaluationConfig


def _merge_settings(target, source):
    for key, value in source.items():
        if isinstance(value, dict) and isinstance(target.get(key), dict):
            _merge_settings(target[key], value)
        else:
            target[key] = value


def _load_pipeline_settings(settings):
    if not isinstance(settings, list):
        return settings

    merged = {}
    for path in settings:
        _merge_settings(merged, yaml.safe_load(Path(path).read_text()))

    return merged


def task_id(task):
    """Hash normalized task contents, excluding any existing task ID."""
    payload = {key: value for key, value in task.items() if key != "task_id"}
    # YAML permits integer mapping keys; manifests represent object keys as strings.
    payload = json.loads(json.dumps(payload, allow_nan=False))
    normed = json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(normed.encode()).hexdigest()


def read_task(manifest, index):
    """Read a zero-based JSONL task and verify its content hash."""
    if index < 0:
        raise ValueError("Task index must be nonnegative")

    with Path(manifest).open() as stream:
        line = next(islice(stream, index, index + 1), None)

    if line is None:
        raise IndexError(f"Manifest has no task {index}")

    task = json.loads(line)
    if task.get("task_id") != task_id(task):
        raise ValueError("Task manifest identity does not match its contents")

    return task


def scene_variants(scene):
    """Resolve scene paths and optional Habitat trajectories."""
    if scene.dataset in ("hm3d", "mp3d"):
        from hydra_python.datasets.readers.habitat import resolve_trajectories

        meshes = sorted(
            p for p in scene.root.glob("*.glb") if ".semantic." not in p.name
        )
        basis = [path for path in meshes if path.name.endswith(".basis.glb")]
        candidates = basis or meshes
        if len(candidates) != 1:
            raise ValueError(f"Expected one scene mesh in {scene.root}")

        scene.options["mesh"] = str(candidates[0])
        trajectory = dict(scene.options.get("trajectory", {}))
        if "poses" in trajectory:
            trajectory["poses"] = trajectory["poses"].format(scene_id=scene.scene_id)
            scene.options["trajectory"] = trajectory

        scenes = resolve_trajectories(scene)
    else:
        scenes = [scene]

    for name in ("labels", "instances"):
        if scene.options.get(name):
            path = Path(scene.options[name].format(scene_id=scene.scene_id))
            scene.options[name] = str(path.resolve())

    return scenes


def plan(config):
    """Yield scene tasks with validated evaluation settings and stable IDs."""
    for dataset in config["datasets"]:
        settings = {**config, **dataset}
        evaluation = settings.get("evaluation")
        if evaluation is not None:
            evaluation = EvaluationConfig.model_validate(evaluation).model_dump(
                mode="json"
            )

        pipeline = _load_pipeline_settings(settings.get("hydra", {}))
        dtype = dataset["type"]
        droot = dataset["root"]
        for scene in discover(dtype, droot, options=dataset.get("options")):
            if dataset.get("scenes") and scene.scene_id not in dataset["scenes"]:
                continue

            for resolved in scene_variants(scene):
                for info in settings.get("semantics", [{"type": "annotations"}]):
                    if info["type"] not in ("annotations", "yoloe"):
                        raise ValueError("Semantics type must be annotations or yoloe")

                    task = {
                        "scene": asdict(resolved),
                        "hydra": pipeline,
                        "semantics": info,
                        "labelspace": info.get(
                            "labelspace", settings.get("labelspace")
                        ),
                    }
                    for key in ("embeddings", "provenance", "backend"):
                        if key in settings:
                            task[key] = settings[key]

                    if evaluation is not None:
                        task["evaluation"] = {
                            **evaluation,
                            "regions": dict(evaluation["regions"]),
                        }
                        reference = task["evaluation"]["regions"]["reference"]
                        if reference is not None:
                            path = Path(
                                reference.format(scene_id=resolved.scene_id)
                            ).resolve()
                            task["evaluation"]["regions"]["reference"] = str(path)
                            task["provenance"] = {
                                **task.get("provenance", {}),
                                "region_reference_sha256": hashlib.sha256(
                                    path.read_bytes()
                                ).hexdigest(),
                            }

                    task["task_id"] = task_id(task)
                    yield task
