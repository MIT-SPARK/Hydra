"""Run isolation and artifact destinations through the Python pipeline."""

import json

import hydra_python as hydra
import imageio.v3 as iio
import numpy as np
import pytest
import spark_dsg as dsg
import yaml

pytestmark = pytest.mark.skipif(
    hydra.BINDINGS_ERROR is not None, reason="Hydra bindings are not built"
)


def make_pipeline(
    path,
    robot_id,
    label,
    name,
    *,
    log_keyframes=False,
    num_threads=1,
    labelspace=None,
    log_to_file=False,
    output=None,
    reliable_keyframes=False,
    log_max_bytes=0,
    log_max_files=3,
    adapters=(),
    save_fields=("color", "depth"),
    backend_enabled=True,
):
    hydra.init_config_context(
        [
            "hydra",
            "--config-utilities-yaml",
            json.dumps(
                {
                    "robot_id": robot_id,
                    "adapters": list(adapters),
                    "log_path": "" if path is None else str(path),
                    "log_to_file": log_to_file,
                    "log_max_bytes": log_max_bytes,
                    "log_max_files": log_max_files,
                    "output": {} if output is None else output,
                    **(
                        {"default_num_threads": num_threads}
                        if num_threads is not None
                        else {}
                    ),
                    "default_verbosity": 0,
                    "labelspace": {
                        "type": "from_config",
                        "total_semantic_labels": label + 1,
                        "invalid_labels": [0],
                        "label_names": [{"label": label, "name": name}],
                    },
                    "active_window": {
                        "tsdf": {
                            "semantic_integrator": {"type": "MLESemanticIntegrator"}
                        }
                    },
                    "frontend": {
                        "enable_mesh_objects": False,
                        "pose_graph_tracker": {"min_pose_separation": 0.0},
                        "keyframe_selector": {
                            "type": "KeyframeSelector",
                            "log_keyframes": log_keyframes,
                            "save_fields": list(save_fields),
                            "block_on_full_queue": reliable_keyframes,
                        },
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
                    }
                    if backend_enabled
                    else {"type": ""},
                }
            ),
        ]
    )
    context = hydra.RunContext(labelspace=labelspace)
    sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
    return hydra.HydraPipeline(sensor, context, show_config=False), context


def step(pipeline, label, stamp=1_000_000_000, translation=None):
    return pipeline.step(
        stamp,
        np.array([1.0, 0.0, 0.0, 0.0]),
        np.zeros(3) if translation is None else translation,
        np.full((48, 48, 3), 127, dtype=np.uint8),
        np.full((48, 48), 2.0, dtype=np.float32),
        np.full((48, 48), label, dtype=np.int32),
    )


def saved_mesh(path):
    graph = dsg.SceneGraph.load(str(path / "frontend/dsg_with_mesh.json"))
    mesh = graph.mesh
    assert mesh is not None
    assert mesh.num_vertices() > 0
    return mesh


def test_optional_backend_reuses_context(tmp_path):
    first = tmp_path / "frontend"
    pipeline, context = make_pipeline(
        first, 0, 1, "wall", backend_enabled=False, log_to_file=True
    )
    pipeline.start()
    pipeline.stop()
    pipeline.save()
    del pipeline
    assert (first / "frontend/dsg.json").is_file()
    assert not (first / "backend").exists()

    second = tmp_path / "backend"
    pipeline, _ = make_pipeline(second, 0, 1, "wall")
    assert step(pipeline, 1)
    pipeline.stop()
    pipeline.save()
    del pipeline
    assert (second / "backend/dsg.json").is_file()

    hydra.init_config_context(
        ["hydra", "--config-utilities-yaml", json.dumps({"backend": {"type": ""}})]
    )
    sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
    pipeline = hydra.HydraPipeline(sensor, context, show_config=False)
    assert step(pipeline, 1)
    pipeline.stop()
    third = tmp_path / "reused"
    pipeline.save(third)
    del pipeline
    assert saved_mesh(third).num_vertices() > 0
    assert not (third / "backend").exists()


@pytest.mark.parametrize("python_labelspace", [False, True])
def test_sequential_labelspaces(tmp_path, python_labelspace):
    """Different runs use their own semantic dimensions, names, and robot IDs."""
    results = []
    contexts = []
    for index, (robot_id, label, name) in enumerate(
        [(0, 1, "wall"), (2, 4, "chair"), (0, 1, "wall")]
    ):
        path = tmp_path / str(index)
        expected_name = f"model_{name}" if python_labelspace else name
        expected_total = label + (2 if python_labelspace else 1)
        if index == 2:
            context = contexts[0]
            sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
            pipeline = hydra.HydraPipeline(sensor, context, show_config=False)
        else:
            labels = None
            if python_labelspace:
                labels = hydra.Labelspace()
                labels.total_labels = expected_total
                labels.invalid_labels = {0}
                labels.label_names = {label: expected_name}

            configured_label = 0 if python_labelspace else label
            pipeline, context = make_pipeline(
                path, robot_id, configured_label, name, labelspace=labels
            )
            contexts.append(context)
            if labels is not None:
                labels.total_labels = 1
                labels.label_names = {}

        assert context.robot_id == robot_id
        assert context.labelspace.total_labels == expected_total
        assert context.labelspace.label_names == {label: expected_name}
        pipeline.start()
        assert step(pipeline, label)
        assert step(pipeline, label, 2_000_000_000)
        pipeline.stop()
        pipeline.save(path)
        graph = dsg.SceneGraph.load(str(path / "frontend/dsg_with_mesh.json"))
        agents = list(graph.get_layer(2, ord("a") + robot_id).nodes)
        assert agents
        assert {node.id.category for node in agents} == {chr(ord("a") + robot_id)}
        mesh = saved_mesh(path)
        assert set(mesh.get_labels()) == {label}
        results.append(mesh.num_vertices())
        with (path / "hydra_config.yaml").open() as stream:
            config = yaml.safe_load(stream)
        assert config["robot_id"] == robot_id
        assert config["labelspace"]["total_semantic_labels"] == expected_total
        assert config["labelspace"]["label_names"] == [
            {"label": label, "name": expected_name}
        ]
        del pipeline

    assert results[0] == results[2]


def test_save_override(tmp_path):
    """A save override leaves the configured run directory as the default."""
    base, override = tmp_path / "base", tmp_path / "override"
    pipeline, _ = make_pipeline(
        base, 0, 1, "wall", log_keyframes=True, log_to_file=True
    )
    assert step(pipeline, 1)
    pipeline.stop()
    pipeline.save(override)
    assert not (base / "hydra_config.yaml").exists()
    assert (base / "hydra.log").is_file()
    assert not (override / "hydra.log").exists()
    assert (base / "frontend/keyframes/1000000000.zip").is_file()
    assert not (override / "frontend/keyframes").exists()
    status = json.loads((override / "frontend/keyframe_status.json").read_text())
    assert status == {"selected": 1, "written": 1}
    override_mesh = saved_mesh(override)
    pipeline.save()
    assert saved_mesh(base).num_vertices() == override_mesh.num_vertices()


def test_threaded_run_and_explicit_output(tmp_path):
    """Draining a threaded run saves its mesh even without a base log directory."""
    pipeline, _ = make_pipeline(None, 1, 2, "wall", log_keyframes=True)
    pipeline.start()
    assert step(pipeline, 2)
    pipeline.stop()
    pipeline.save()
    pipeline.save(tmp_path)
    assert set(saved_mesh(tmp_path).get_labels()) == {2}
    assert not (tmp_path / "frontend/keyframes").exists()


def test_reconstruction_restores_context_settings(tmp_path):
    """A reconstruction run restores its context before later runs inherit defaults."""
    contexts = []
    for threads in (1, 2):
        hydra.init_config_context(
            ["hydra", "-c", json.dumps({"default_num_threads": threads})]
        )
        contexts.append(hydra.RunContext())

    sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
    reconstruction = hydra.ReconstructionPipeline(sensor, contexts[0])
    assert reconstruction.step(
        1_000_000_000,
        np.array([1.0, 0.0, 0.0, 0.0]),
        np.zeros(3),
        np.full((48, 48, 3), 127, dtype=np.uint8),
        np.full((48, 48), 2.0, dtype=np.float32),
    )
    assert reconstruction.mesh.num_vertices() > 0
    del reconstruction

    pipeline, _ = make_pipeline(tmp_path, 0, 1, "wall", num_threads=None)
    pipeline.stop()
    pipeline.save()
    with (tmp_path / "hydra_config.yaml").open() as stream:
        config = yaml.safe_load(stream)
    assert config["default_num_threads"] == 1


@pytest.mark.parametrize("dataset,horizon", [("habitat", 15.0), ("sidpac", 100.0)])
def test_dataset_deformation_settings(tmp_path, dataset, horizon):
    """Dataset deformation tuning reaches the constructed frontend and saved config."""
    sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
    pipeline = hydra.load_pipeline(sensor, dataset, "ade20k_mp3d", output_path=tmp_path)
    assert step(pipeline, 1)
    pipeline.stop()
    pipeline.save()
    assert saved_mesh(tmp_path).num_vertices() > 0
    with (tmp_path / "hydra_config.yaml").open() as stream:
        config = yaml.safe_load(stream)
    assert config["frontend"]["deformation_graph_builder"]["horizon_s"] == horizon
    assert config["frontend"]["deformation_graph_builder"]["resolution"] == 2.5


def test_file_logging_and_save_before_input(tmp_path):
    """Logging startup must respect run output allocation before any frames arrive."""
    logs = tmp_path / "diagnostics"
    output = tmp_path / "run"
    output.mkdir()
    marker = output / "existing.txt"
    marker.write_text("preserve")
    hydra.set_log_directory(logs)
    pipeline, _ = make_pipeline(output, 0, 2, "empty")
    assert marker.read_text() == "preserve"
    pipeline.start()
    pipeline.stop()
    pipeline.save()
    assert (output / "hydra_config.yaml").is_file()
    assert marker.read_text() == "preserve"
    hydra.set_log_to_stderr()
    assert (logs / "hydra.log").is_file()
    assert (logs / "hydra.log").stat().st_size > 0


def test_run_log_file_follows_active_context_before_input(tmp_path):
    """File diagnostics follow allocated run directories, including context reuse."""
    first = tmp_path / "first"
    allocated = first / "allocated"
    allocated.mkdir(parents=True)
    old = allocated / "old.txt"
    old.write_text("remove")
    marker = first / "keep.txt"
    marker.write_text("preserve")
    pipeline, context = make_pipeline(
        first,
        0,
        1,
        "wall",
        log_to_file=True,
        log_max_bytes=5 * 1024**2,
        log_max_files=1,
        output={
            "use_timestamp": True,
            "timestamp_format": "allocated",
            "overwrite": True,
        },
    )
    pipeline.stop()
    pipeline.save()
    del pipeline
    first_log = allocated / "hydra.log"
    first_size = first_log.stat().st_size
    assert first_size > 0
    assert (allocated / "hydra_config.yaml").is_file()
    assert not (first / "hydra.log").exists()
    assert not old.exists()
    assert marker.read_text() == "preserve"

    second = tmp_path / "second"
    pipeline, _ = make_pipeline(second, 0, 1, "wall", log_to_file=True)
    pipeline.stop()
    pipeline.save()
    del pipeline
    second_log = second / "hydra.log"
    second_size = second_log.stat().st_size
    assert second_size > 0
    assert first_log.stat().st_size == first_size

    disabled = tmp_path / "disabled"
    pipeline, _ = make_pipeline(disabled, 0, 1, "wall")
    pipeline.stop()
    pipeline.save()
    del pipeline
    assert (disabled / "hydra_config.yaml").is_file()
    assert not (disabled / "hydra.log").exists()
    assert first_log.stat().st_size == first_size
    assert second_log.stat().st_size == second_size

    sensor = hydra.make_camera(40.0, 40.0, 23.5, 23.5, 48, 48)
    pipeline = hydra.HydraPipeline(sensor, context, show_config=False)
    pipeline.stop()
    pipeline.save()
    del pipeline
    assert first_log.stat().st_size > first_size
    assert second_log.stat().st_size == second_size
    assert marker.read_text() == "preserve"


def test_run_file_logging_respects_disabled_directory_allocation(tmp_path):
    """Enabling diagnostic files must not bypass the run's allocation policy."""
    path = tmp_path / "unallocated"
    with pytest.raises(ValueError, match="Run log directory does not exist"):
        make_pipeline(path, 0, 1, "wall", log_to_file=True, output={"allocate": False})

    assert not path.exists()


def test_input_adapter_rectifies_depth_before_keyframe_logging(tmp_path):
    from hydra_python.image_store.inputdata import read_input_zip

    intrinsics = [[20, 0, 11.75], [0, 20, 11.75], [0, 0, 1]]
    pose = np.eye(4)
    pose[2, 3] = 2
    adapter = {
        "type": "DepthImageRectifier",
        "intrinsics": intrinsics,
        "color_T_depth": pose.tolist(),
    }
    pipeline, _ = make_pipeline(
        tmp_path, 0, 1, "wall", log_keyframes=True, adapters=[adapter]
    )
    assert pipeline.step(
        1_000_000_000,
        np.array([1.0, 0, 0, 0]),
        np.zeros(3),
        np.full((48, 48, 3), 127, np.uint8),
        np.full((24, 24), 2.0, np.float32),
        np.ones((48, 48), np.int32),
    )
    pipeline.stop()
    pipeline.save()
    record = read_input_zip(tmp_path / "frontend/keyframes/1000000000.zip")
    assert record.depth.shape == (48, 48)
    assert np.count_nonzero(record.depth) == 24 * 24
    assert np.all(record.depth[12:36, 12:36] == 4.0)


def test_pose_matrix_is_preserved_in_keyframes(tmp_path):
    from hydra_python.image_store.inputdata import read_input_zip

    pipeline, _ = make_pipeline(tmp_path, 0, 1, "wall", log_keyframes=True)
    pose = np.eye(4)
    pose[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    pose[:3, 3] = [1, 2, 3]
    assert pipeline.step(
        1_000_000_000,
        pose,
        np.full((48, 48, 3), 127, np.uint8),
        np.full((48, 48), 2.0, np.float32),
        np.ones((48, 48), np.int32),
    )
    pipeline.stop()
    pipeline.save()
    record = read_input_zip(tmp_path / "frontend/keyframes/1000000000.zip")
    assert np.allclose(record.world_T_body, pose, atol=1e-12)


def test_pipeline_rejects_nonrigid_pose_matrix(tmp_path):
    pipeline, _ = make_pipeline(tmp_path, 0, 1, "wall")
    pose = np.diag([2.0, 1, 1, 1])
    with pytest.raises(ValueError, match="rigid body pose"):
        pipeline.step(
            1_000_000_000,
            pose,
            np.full((48, 48, 3), 127, np.uint8),
            np.full((48, 48), 2.0, np.float32),
            np.ones((48, 48), np.int32),
        )

    pipeline.stop()


def test_pose_matrix_forwards_instance_mask(tmp_path):
    pipeline, _ = make_pipeline(
        tmp_path, 0, 1, "wall", log_keyframes=True, save_fields=("instances",)
    )
    instances = np.zeros((48, 48), np.int16)
    instances[12:24, 8:20] = 14
    try:
        assert pipeline.step(
            1_000_000_000,
            np.eye(4),
            np.full((48, 48, 3), 127, np.uint8),
            np.full((48, 48), 2.0, np.float32),
            np.ones((48, 48), np.int32),
            instances=instances,
        )
    finally:
        pipeline.stop()

    path = tmp_path / "frontend/keyframes/1000000000.zip/instances.tiff"
    np.testing.assert_array_equal(iio.imread(path, plugin="pillow"), instances)


def test_pose_matrix_accepts_features_without_instance_masks(tmp_path):
    from hydra_python.image_store.inputdata import read_input_zip

    pipeline, _ = make_pipeline(
        tmp_path, 0, 1, "wall", log_keyframes=True, save_fields=("features",)
    )
    try:
        assert pipeline.step(
            1_000_000_000,
            np.eye(4),
            np.full((48, 48, 3), 127, np.uint8),
            np.full((48, 48), 2.0, np.float32),
            np.ones((48, 48), np.int32),
            feature=np.array([0.25, 0.75], np.float32),
        )
    finally:
        pipeline.stop()

    record = read_input_zip(tmp_path / "frontend/keyframes/1000000000.zip")
    np.testing.assert_array_equal(record.feature, [0.25, 0.75])


@pytest.mark.parametrize(
    "value,dtype", [(32768, np.int32), (-32769, np.int32), (2**32 - 1, np.uint32)]
)
def test_pose_matrix_rejects_instance_ids_outside_native_range(tmp_path, value, dtype):
    pipeline, _ = make_pipeline(tmp_path, 0, 1, "wall")
    try:
        with pytest.raises(ValueError, match="Instance IDs"):
            pipeline.step(
                1_000_000_000,
                np.eye(4),
                np.full((48, 48, 3), 127, np.uint8),
                np.full((48, 48), 2.0, np.float32),
                np.ones((48, 48), np.int32),
                instances=np.full((48, 48), value, dtype),
            )
    finally:
        pipeline.stop()
