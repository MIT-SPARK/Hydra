"""Dataset geometry and durable result behavior, including a real binding run."""

import json

import hydra_python as hydra
import imageio.v3 as iio
import numpy as np
import pytest
import yaml
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.readers import PreparedReader
from hydra_python.datasets.runner import pipeline_config, run_task
from hydra_python.datasets.tasks import plan, read_task, task_id
from hydra_python.datasets.types import SceneSpec
from hydra_python.image_store import ImageStore


def scene_fixture(root):
    scene = root / "scene"
    scene.mkdir(parents=True)
    camera = {"width": 48, "height": 48, "fx": 40.0, "fy": 40.0, "cx": 23.5, "cy": 23.5}
    iio.imwrite(scene / "rgb.png", np.full((48, 48, 3), [200, 40, 10], np.uint8))
    iio.imwrite(scene / "depth.png", np.full((48, 48), 2000, np.uint16))
    iio.imwrite(scene / "labels.png", np.ones((48, 48), np.uint8))
    rows = []
    for index in range(3):
        pose = np.eye(4)
        pose[0, 3] = index * 0.1
        rows.append(
            {
                "id": str(index),
                "timestamp_ns": (index + 1) * 1_000_000_000,
                "world_T_camera": pose.tolist(),
                "rgb": "rgb.png",
                "depth": "depth.png",
                "labels": "labels.png",
            }
        )

    (scene / "scene.json").write_text(
        json.dumps({"camera": camera, "depth_scale": 0.001, "frames": rows})
    )
    return scene


def settings(root):
    return {
        "datasets": [{"type": "prepared", "root": str(root), "release": "fixture-v1"}],
        "labelspace": {
            "type": "from_config",
            "total_semantic_labels": 2,
            "invalid_labels": [0],
            "label_names": [{"label": 1, "name": "wall"}],
        },
        "hydra": {
            "default_num_threads": 1,
            "active_window": {
                "tsdf": {"semantic_integrator": {"type": "MLESemanticIntegrator"}}
            },
            "frontend": {
                "keyframe_selector": {
                    "keyframe_policy": {
                        "type": "DistancePolicy",
                        "min_time_separation_s": 0.0,
                        "min_pose_separation": 0.0,
                    }
                },
                "enable_mesh_objects": False,
                "pose_graph_tracker": {"min_pose_separation": 0.0},
            },
            "backend": {
                "pgmo": {
                    "covariance": {
                        "odom": 0.01,
                        "loop_close": 0.05,
                        "prior": 0.01,
                        "mesh_mesh": 0.01,
                        "pose_mesh": 0.01,
                    }
                }
            },
        },
    }


def test_prepared_reader_and_manifest_identity(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    reader = PreparedReader(SceneSpec("prepared", str(scene), "scene"))
    frames = list(reader)
    assert len(frames) == 3
    assert np.all(frames[0].depth == 2)
    assert frames[2].world_T_body[0, 3] == 0.2
    config = settings(scene.parent)
    config["semantics"] = [{"type": "annotations", "mapping": {1: 1, 2: 1, 10: 1}}]
    task = next(plan(config))
    manifest = tmp_path / "tasks.jsonl"
    manifest.write_text(json.dumps(task) + "\n")
    restored = read_task(manifest, 0)
    assert restored["task_id"] == task["task_id"]
    assert restored["semantics"]["mapping"] == {"1": 1, "2": 1, "10": 1}
    task["hydra"]["default_num_threads"] = 2
    assert task_id(task) != task["task_id"]
    manifest.write_text(json.dumps(task) + "\n")
    with pytest.raises(ValueError, match="identity"):
        read_task(manifest, 0)


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_empty_learned_segmentation_preserves_rgbd(tmp_path, monkeypatch):
    import hydra_python.datasets.runner as runner

    class EmptyPredictor:
        def __init__(self, config):
            pass

        def predict(self, rgb):
            return np.zeros(rgb.shape[:2], dtype=np.int32), np.zeros(
                rgb.shape[:2], dtype=np.int32
            )

    monkeypatch.setattr(runner, "YoloePredictor", EmptyPredictor)
    scene = scene_fixture(tmp_path / "inputs")
    config = settings(scene.parent)
    config["semantics"] = [{"type": "yoloe"}]
    # Unknown semantics still carry valid geometry; object filters exclude label zero.
    config["labelspace"]["invalid_labels"] = []
    task = next(plan(config))
    output = run_task(task, tmp_path / "results", tmp_path / "scratch")
    result = validate_result(output)
    assert result["frames_processed"] == 3


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_worker_skips_unusable_frames(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    # Recorded streams may begin with depth frames that have no valid observations.
    iio.imwrite(scene / "empty.png", np.zeros((48, 48), np.uint16))
    metadata = json.loads((scene / "scene.json").read_text())
    metadata["frames"] = [
        {**metadata["frames"][0], "id": "empty", "depth": "empty.png"},
        {**metadata["frames"][0], "id": "unknown", "labels": "empty.png"},
        *metadata["frames"],
    ]
    for index, row in enumerate(metadata["frames"]):
        row["timestamp_ns"] = index * 1_000_000_000

    (scene / "scene.json").write_text(json.dumps(metadata))
    config = settings(scene.parent)
    config["hydra"]["active_window"]["full_update_separation_s"] = 1.0
    task = next(plan(config))
    scratch = tmp_path / "scratch"
    output = run_task(task, tmp_path / "output", scratch)
    result = validate_result(output)
    assert result["frames_processed"] == 3


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_worker_publishes_compact_result(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    config = settings(scene.parent)
    config["semantics"] = [{"type": "annotations", "mapping": {1: 1}}]
    output = run_task(next(plan(config)), tmp_path / "output", tmp_path / "scratch")
    assert validate_result(output)["frames_processed"] == 3
    assert (
        b"format binary_little_endian"
        in (output / "backend/mesh.ply").read_bytes()[:100]
    )
    assert (output / "hydra.log").is_file()
    assert (output / "timing_stats.csv").is_file()
    assert not (output / "frontend/keyframes").exists()
    assert not (output / "frontend/dsg.json").exists()
    assert not (output / "backend/dsg_with_mesh.json").exists()
    assert not (output / "backend/deformation_graph.json").exists()
    with ImageStore.open(output) as images:
        frames = list(images.frames())
        assert len(frames) == 3
        assert iio.imread(frames[0].rgb_path).shape == (48, 48, 3)
        assert all(f.anchor_node_id is not None for f in frames)
        assert all(f.rgb_path.exists() and f.depth_path.exists() for f in frames)


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_deferred_backend_preserves_frontend(tmp_path):
    import spark_dsg
    from hydra_python.datasets.artifacts import load_result
    from hydra_python.datasets.backend import run_backend

    scene = scene_fixture(tmp_path / "inputs")
    config = settings(scene.parent)
    config["hydra"]["backend"] = {"type": ""}
    config["backend"] = {
        "update_functors": {"buildings": {"type": "UpdateBuildingsFunctor"}}
    }
    task = next(plan(config))
    frontend = run_task(task, tmp_path / "frontend", tmp_path / "scratch")
    assert validate_result(frontend)["graph_stage"] == "frontend"
    assert not (frontend / "backend").exists()
    graph_path = frontend / "frontend/dsg.sparkdsg"
    graph = load_result(frontend)
    room = spark_dsg.NodeSymbol("R", 0).value
    graph.add_node("ROOMS", room, spark_dsg.SemanticNodeAttributes())
    graph.save(str(graph_path), False)
    original = graph_path.read_bytes()

    output = run_backend(frontend, tmp_path / "backend")
    graph = load_result(output)
    assert graph.get_layer("BUILDINGS").num_nodes() == 1
    building = next(iter(graph.get_layer("BUILDINGS").nodes))
    assert room in building.children()
    assert validate_result(output)["graph_stage"] == "backend"
    assert graph_path.read_bytes() == original
    assert (output / "frontend_timing_stats.csv").is_file()
    assert run_backend(frontend, tmp_path / "backend") == output


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_backend_settings_change_sequentially(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    config = settings(scene.parent)
    config["hydra"]["backend"] = {"type": ""}
    frontend = run_task(next(plan(config)), tmp_path / "results", tmp_path / "scratch")
    assert validate_result(frontend)["graph_stage"] == "frontend"

    config["hydra"]["backend"] = settings(scene.parent)["hydra"]["backend"]
    backend = run_task(next(plan(config)), tmp_path / "results", tmp_path / "scratch")
    assert validate_result(backend)["graph_stage"] == "backend"
    assert not (frontend / "backend").exists()


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_retry_validates_existing_result(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    task = next(plan(settings(scene.parent)))
    scratch = tmp_path / "scratch"
    output = run_task(task, tmp_path / "output", scratch)
    result = validate_result(output)
    assert run_task(task, tmp_path / "output", scratch) == output
    assert not list(scratch.iterdir())
    result["status"] = "incomplete"
    (output / "result.json").write_text(json.dumps(result))
    with pytest.raises(ValueError, match="incomplete"):
        run_task(task, tmp_path / "output", scratch)


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_worker_does_not_read_past_frame_budget(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    metadata = json.loads((scene / "scene.json").read_text())
    metadata["frames"].append(
        {
            **metadata["frames"][-1],
            "id": "3",
            "timestamp_ns": 4_000_000_000,
            "rgb": "outside-budget.png",
        }
    )
    (scene / "scene.json").write_text(json.dumps(metadata))
    config = settings(scene.parent)
    config["datasets"][0]["options"] = {"max_frames": 3}
    output = run_task(next(plan(config)), tmp_path / "output", tmp_path / "scratch")
    assert validate_result(output)["frames_processed"] == 3


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_failed_worker_keeps_scratch_for_debugging(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    metadata = json.loads((scene / "scene.json").read_text())
    del metadata["frames"][0]["labels"]
    (scene / "scene.json").write_text(json.dumps(metadata))
    task = next(plan(settings(scene.parent)))
    scratch = tmp_path / "scratch"
    with pytest.raises(ValueError, match="semantic labels unavailable"):
        run_task(task, tmp_path / "output", scratch)

    assert not (tmp_path / "output" / task["task_id"]).exists()
    failed = list(scratch.iterdir())
    assert len(failed) == 1
    assert (failed[0] / "task.json").is_file()


def test_dataset_specific_settings_do_not_share_taxonomies(tmp_path):
    import copy

    scene = scene_fixture(tmp_path / "inputs")
    config = settings(scene.parent)
    second = copy.deepcopy(config["datasets"][0])
    second.update(
        labelspace={
            "type": "from_config",
            "total_semantic_labels": 3,
            "invalid_labels": [0],
        },
        semantics=[{"type": "annotations", "mapping": {1: 2}}],
        hydra={"default_verbosity": 2},
    )
    config["datasets"].append(second)
    tasks = list(plan(config))
    assert len(tasks) == 2
    assert tasks[0]["labelspace"]["total_semantic_labels"] == 2
    assert tasks[1]["labelspace"]["total_semantic_labels"] == 3
    assert tasks[1]["semantics"]["mapping"] == {1: 2}
    assert tasks[1]["hydra"] == {"default_verbosity": 2}
    assert "active_window" in tasks[0]["hydra"]
    assert config["labelspace"]["total_semantic_labels"] == 2


def test_worker_preserves_khronos_output_settings(tmp_path):
    active_window = {
        "type": "ActiveWindow",
        "min_output_separation": 0.75,
        "detach_object_extraction": True,
    }
    task = {"hydra": {"active_window": active_window}, "labelspace": {}}
    config = pipeline_config(task, tmp_path)
    assert config["active_window"] == {**active_window, "max_input_queue_size": 5}


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_worker_drains_bounded_input_queue_at_configured_output_rate(tmp_path):
    scene = scene_fixture(tmp_path / "inputs")
    metadata = json.loads((scene / "scene.json").read_text())
    first = metadata["frames"][0]
    metadata["frames"] = [
        {**first, "id": str(i), "timestamp_ns": i * 1_000_000_000} for i in range(1, 10)
    ]
    (scene / "scene.json").write_text(json.dumps(metadata))
    config = settings(scene.parent)
    config["hydra"]["active_window"].update(
        max_input_queue_size=1, full_update_separation_s=2.0
    )
    output = run_task(next(plan(config)), tmp_path / "output", tmp_path / "scratch")
    assert validate_result(output)["frames_processed"] == 9
    with ImageStore.open(output) as store:
        stamps = [frame.timestamp_ns for frame in store.frames()]

    assert stamps == [i * 1_000_000_000 for i in (1, 3, 5, 7, 9)]
    saved = yaml.safe_load((output / "hydra_config.yaml").read_text())
    assert saved["active_window"]["full_update_separation_s"] == 2.0
    assert saved["active_window"]["max_input_queue_size"] == 1
