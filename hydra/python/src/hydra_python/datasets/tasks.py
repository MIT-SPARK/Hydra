"""Plan dataset scenes."""

import hashlib
import json
from dataclasses import asdict
from itertools import islice
from pathlib import Path

import yaml

from hydra_python.datasets.readers import discover


def task_id(task):
    payload = {key: value for key, value in task.items() if key != "task_id"}
    # YAML permits integer mapping keys; manifests represent object keys as strings.
    payload = json.loads(json.dumps(payload, allow_nan=False))
    return hashlib.sha256(
        json.dumps(
            payload, sort_keys=True, separators=(",", ":"), allow_nan=False
        ).encode()
    ).hexdigest()


def read_task(manifest, index):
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


def load_pipeline_settings(settings):
    if not isinstance(settings, list):
        return settings

    merged = {}
    for path in settings:
        merge(merged, yaml.safe_load(Path(path).read_text()))

    return merged


def plan(config):
    for dataset in config["datasets"]:
        settings = {**config, **dataset}
        pipeline = load_pipeline_settings(settings.get("hydra", {}))
        for scene in discover(
            dataset["type"], dataset["root"], options=dataset.get("options")
        ):
            if dataset.get("scenes") and scene.scene_id not in dataset["scenes"]:
                continue

            if scene.options.get("labels"):
                scene.options["labels"] = str(
                    Path(
                        scene.options["labels"].format(scene_id=scene.scene_id)
                    ).resolve()
                )

            for semantic in settings.get("semantics", [{"type": "annotations"}]):
                if semantic["type"] not in ("annotations", "yoloe"):
                    raise ValueError("Semantics type must be annotations or yoloe")

                task = {
                    "scene": asdict(scene),
                    "hydra": pipeline,
                    "semantics": semantic,
                    "labelspace": semantic.get(
                        "labelspace", settings.get("labelspace")
                    ),
                }
                task["task_id"] = task_id(task)
                yield task


def merge(target, source):
    for key, value in source.items():
        if isinstance(value, dict) and isinstance(target.get(key), dict):
            merge(target[key], value)
        else:
            target[key] = value
