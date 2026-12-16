"""Run one planned dataset scene."""

import copy
import json
import os
import shutil
import sys
import tempfile
import time
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path

from hydra_python.datasets.artifacts import publish, validate_result, write_json
from hydra_python.datasets.models import (
    ImageEncoder,
    YoloePredictor,
    predict_instances,
    semantic_labels,
)
from hydra_python.datasets.readers import open_scene
from hydra_python.datasets.types import SceneSpec
from hydra_python.evaluation.config import EvaluationConfig


def _feed_frames(
    task, pipeline, reader, sensor, labelspace, encoder=None, observations=None
):
    import hydra_python as hydra

    scene = reader.scene
    processed = 0
    predictor = (
        YoloePredictor(task["semantics"])
        if task["semantics"]["type"] == "yoloe"
        else None
    )

    previous = None
    stride = int(scene.options.get("stride", 1))
    frame_limit = scene.options.get("max_frames")
    if stride < 1 or (frame_limit is not None and frame_limit < 1):
        raise ValueError("Frame stride and budget must be positive")

    frames = enumerate(reader)
    while frame_limit is None or processed < frame_limit:
        try:
            frame_index, frame = next(frames)
        except StopIteration:
            break

        if frame_index % stride:
            continue

        if not hydra.has_valid_measurements(sensor, frame.depth):
            continue

        annotation_frame = replace(frame) if observations is not None else None
        if predictor is not None:
            frame.labels, frame.instances = predict_instances(
                frame, predictor, upright=task["semantics"].get("upright", False)
            )

        frame.labels = semantic_labels(frame, task["semantics"], None)
        if encoder is not None:
            frame.feature = encoder(frame.rgb)

        if previous is not None and frame.timestamp_ns <= previous:
            raise ValueError(f"{frame.source_id}: timestamps must increase strictly")

        previous = frame.timestamp_ns
        if not hydra.has_valid_measurements(
            sensor, frame.depth, frame.labels, labelspace
        ):
            continue

        extra = {}
        if frame.instances is not None:
            extra["instances"] = frame.instances

        if frame.feature is not None:
            extra["feature"] = frame.feature

        success = pipeline.step(
            frame.timestamp_ns,
            frame.world_T_body,
            frame.rgb,
            frame.depth,
            frame.labels,
            **extra,
        )
        if not success:
            raise RuntimeError(f"Hydra rejected frame {frame.source_id}")

        if observations is not None:
            observations.add(annotation_frame)

        processed += 1

    if not processed:
        raise ValueError("Dataset sequence contained no usable frames")

    return processed


def _build_store(staging, frontend_only):
    from hydra_python.image_store import FrameKind, ImageStore, finalize_store, index

    frontend = staging / "frontend" / ("dsg.sparkdsg" if frontend_only else "dsg.json")
    stats = index(
        staging,
        hydra=staging,
        keyframes=staging / "frontend/keyframes",
        dsg=frontend if frontend_only else staging / "backend/dsg.sparkdsg",
        frontend_dsg=frontend,
        invalidate_depth_overflow=True,
    )
    status = json.loads((staging / "frontend/keyframe_status.json").read_text())
    with ImageStore.open(staging / "image_store", index=False) as images:
        frames = list(images.frames(kind=FrameKind.KEYFRAME))
        if not frames or any(
            f.rgb_path is None or f.depth_path is None for f in frames
        ):
            raise ValueError("Image store is empty or missing RGB/depth")

    if not (
        status["selected"]
        == status["written"]
        == stats.get("keyframe_archives", 0)
        == len(frames)
    ):
        raise ValueError(f"Keyframe count mismatch: {status}, {stats}")

    if stats.get("keyframes_failed", 0):
        raise ValueError(f"Failed keyframe indexing: {stats}")

    finalize_store(staging / "image_store")
    write_json(staging / "image_store/indexing.json", stats)
    shutil.rmtree(staging / "frontend/keyframes")
    if not frontend_only:
        frontend.unlink()


def _run_pipeline(task, staging, reader, context, encoder=None, evaluation=None):
    import hydra_python as hydra

    pipeline = None
    try:
        scene = reader.scene
        calibration = reader.camera.config
        calibration.min_range = scene.options.get("min_range_m", 0.1)
        calibration.max_range = scene.options.get("max_range_m", 5.0)
        sensor = hydra.Camera(calibration, scene.scene_id)
        capacity = task["hydra"].get("active_window", {}).get("max_input_queue_size", 5)
        pipeline = hydra.HydraPipeline(
            sensor, context, max_queue_size=capacity, show_config=False
        )
        pipeline.start()
        observations = None
        if evaluation is not None:
            from hydra_python.evaluation.observations import Observations

            observations = Observations(calibration, evaluation)

        processed = _feed_frames(
            task, pipeline, reader, sensor, context.labelspace, encoder, observations
        )
        pipeline.stop()
        pipeline.save()
        if observations is not None:
            observations.save(staging)

        frontend_only = task["hydra"].get("backend", {}).get("type") == ""
        _build_store(staging, frontend_only)
        return {
            "frames_processed": processed,
            "graph_stage": "frontend" if frontend_only else "backend",
        }
    finally:
        if pipeline is not None:
            pipeline.stop()


def pipeline_config(task, staging):
    """Copy task settings and configure artifacts for the staging directory."""
    config = copy.deepcopy(task["hydra"])
    config.update(
        log_path=str(staging),
        log_to_file=True,
        log_max_bytes=5 * 1024**2,
        log_max_files=3,
        enable_pgmo_logging=False,
        save_raw_timing=config.get("save_raw_timing", False),
        labelspace=task["labelspace"],
    )
    config.setdefault(
        "default_num_threads", int(os.environ.get("SLURM_CPUS_PER_TASK", "4"))
    )
    config.setdefault("default_verbosity", 0)
    config.setdefault("active_window", {}).setdefault("max_input_queue_size", 5)
    config.setdefault("frontend", {}).update(
        save_graph_mode="JSON", save_mesh_mode="NONE"
    )
    frontend_only = config.get("backend", {}).get("type") == ""
    if frontend_only:
        config["frontend"].update(save_graph_mode="BINARY", save_mesh_mode="BINARY")

    config["frontend"].setdefault("keyframe_selector", {}).update(
        type="KeyframeSelector",
        log_keyframes=True,
        save_fields=["color", "depth"],
        block_on_full_queue=True,
    )
    if not frontend_only:
        config.setdefault("backend", {}).update(
            save_graph_mode="BINARY",
            save_mesh_mode="BINARY",
            save_deformation_graph=False,
        )

    return config


def process(task, staging):
    """Run a scene into staging and return its processed frame count."""
    import hydra_python as hydra

    evaluation = task.get("evaluation")
    evaluation = (
        EvaluationConfig.model_validate(evaluation) if evaluation is not None else None
    )
    if hydra.BINDINGS_ERROR is not None:
        raise RuntimeError(
            "Hydra native Python bindings are required"
        ) from hydra.BINDINGS_ERROR

    scene = SceneSpec(**task["scene"])
    config = pipeline_config(task, staging)
    frontend_only = config.get("backend", {}).get("type") == ""
    backend = (
        copy.deepcopy(task.get("backend", {})) if frontend_only else config["backend"]
    )
    encoder = ImageEncoder(task["embeddings"]) if task.get("embeddings") else None
    if encoder is not None and backend:
        queries = encoder.queries(task["embeddings"]["region_prompts"])
        backend["update_functors"]["regions"]["clustering"]["queries"] = queries

    if frontend_only and backend:
        write_json(staging / "backend_config.json", backend)

    write_json(staging / "pipeline.json", config)
    hydra.init_config_context(["hydra", "--config-utilities-yaml", json.dumps(config)])
    reader = None
    try:
        context = hydra.RunContext()
        write_json(staging / "task.json", task)
        reader = open_scene(scene)
        paths = config.get("paths", [])
        plugins = (
            hydra.external_plugins(*paths, verbose=False, trace_allocations=False)
            if paths
            else nullcontext()
        )
        with plugins:
            return _run_pipeline(task, staging, reader, context, encoder, evaluation)
    finally:
        if hasattr(reader, "close"):
            reader.close()

        hydra.set_log_to_stderr()


def run_task(task, output_root, scratch_root=None):
    """Publish a completed task, reusing an existing result after validation."""
    output_root = Path(output_root).resolve()
    destination = output_root / task["task_id"]
    if destination.exists():
        result = validate_result(destination)
        if result["task_id"] != task["task_id"]:
            raise ValueError("Existing result belongs to a different task")

        return destination

    if scratch_root is None:
        scratch_root = os.environ.get("SLURM_TMPDIR", tempfile.gettempdir())

    scratch_root = Path(scratch_root)
    scratch_root.mkdir(parents=True, exist_ok=True)
    staging = Path(
        tempfile.mkdtemp(prefix=f"hydra-{task['task_id'][:12]}-", dir=scratch_root)
    )
    started = time.monotonic()
    try:
        result = process(task, staging)
        result.update(
            status="complete",
            task_id=task["task_id"],
            duration_s=time.monotonic() - started,
        )
        write_json(staging / "result.json", result)
        publish(staging, destination)
    except BaseException:
        print(f"Failed run retained at {staging}", file=sys.stderr)
        raise

    shutil.rmtree(staging)
    return destination
