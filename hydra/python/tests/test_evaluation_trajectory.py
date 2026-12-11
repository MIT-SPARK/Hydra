"""Trajectory evaluation preserves frame conventions and isolates alignment."""

from datetime import timedelta

import numpy as np
import pytest
import spark_dsg
from hydra_python.evaluation.config import TrajectoryConfig
from hydra_python.evaluation.trajectory import (
    graph_trajectory,
    read_trajectory,
    trajectory_scores,
)


@pytest.fixture
def trajectories(tmp_path):
    pytest.importorskip("evo")
    graph = spark_dsg.SceneGraph()
    agent_layer = graph.get_layer_key("AGENTS").layer
    graph.add_layer(agent_layer, ord("b"))
    points = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 1]])
    reference = tmp_path / "trajectory.csv"
    rows = []
    for index, point in enumerate(points):
        attrs = spark_dsg.AgentNodeAttributes()
        attrs.position = point + [3, 4, 5]
        attrs.timestamp = timedelta(seconds=index)
        attrs.world_R_body = spark_dsg.Quaternion(1, 0, 0, 0)
        graph.add_node(agent_layer, spark_dsg.NodeSymbol("b", index), attrs, ord("b"))
        rows.append([index * 1e9 + 5_000_000, *point, 1, 0, 0, 0])

    np.savetxt(
        reference,
        rows,
        delimiter=",",
        header="timestamp_ns,x,y,z,qw,qx,qy,qz",
        comments="",
    )
    return graph_trajectory(graph, "b"), read_trajectory(reference)


def test_graph_csv_alignment_uses_seconds_and_does_not_modify_inputs(trajectories):
    prediction, reference = trajectories
    before = prediction.positions_xyz.copy()
    result = trajectory_scores(prediction, reference)
    assert result["matched"] == 4
    assert result["translation_rmse_m"] == pytest.approx(0, abs=1e-12)
    assert result["rotation_rmse_deg"] == pytest.approx(0, abs=1e-10)
    np.testing.assert_allclose(
        np.asarray(result["reference_T_prediction"])[:3, 3], [-3, -4, -5]
    )
    np.testing.assert_array_equal(prediction.positions_xyz, before)


def test_timestamp_tolerance_is_applied_in_seconds(trajectories):
    from evo.core.sync import SyncException

    prediction, reference = trajectories
    with pytest.raises(SyncException, match="no matching timestamps"):
        trajectory_scores(
            prediction, reference, TrajectoryConfig(max_time_diff_s=0.001)
        )


def test_pose_errors_preserve_translation_and_quaternion_conventions(trajectories):
    from evo.core import trajectory

    prediction, reference = trajectories
    quarter_turn = np.tile([np.sqrt(0.5), 0, 0, np.sqrt(0.5)], (4, 1))
    rotated = trajectory.PoseTrajectory3D(
        timestamps=prediction.timestamps,
        positions_xyz=prediction.positions_xyz,
        orientations_quat_wxyz=quarter_turn,
    )
    result = trajectory_scores(rotated, reference, TrajectoryConfig(alignment="none"))
    assert result["translation_rmse_m"] == pytest.approx(np.sqrt(50))
    assert result["rotation_error_deg"] == pytest.approx([90] * 4)


def test_first_pose_alignment_is_available(trajectories):
    prediction, reference = trajectories
    aligned = trajectory_scores(
        prediction, reference, TrajectoryConfig(alignment="origin")
    )
    assert aligned["translation_rmse_m"] == pytest.approx(0, abs=1e-12)


def test_missing_evo_is_reported_when_trajectory_evaluation_is_used(
    monkeypatch, tmp_path
):
    import sys

    monkeypatch.setitem(sys.modules, "evo.core.trajectory", None)
    with pytest.raises(ImportError, match=r"Install hydra_python\[evaluation\]"):
        read_trajectory(tmp_path / "unused.csv")


def test_odsg_reference_csv_ignores_velocity_and_bias_columns(tmp_path):
    pytest.importorskip("evo")
    path = tmp_path / "reference.csv"
    path.write_text(
        "#timestamp,x,y,z,qw,qx,qy,qz,vx,vy,vz\n11490000000,1,2,3,1,0,0,0,10,20,30\n"
    )
    reference = read_trajectory(path)
    assert reference.timestamps.tolist() == [11.49]
    np.testing.assert_array_equal(reference.positions_xyz, [[1, 2, 3]])
    np.testing.assert_array_equal(reference.orientations_quat_wxyz, [[1, 0, 0, 0]])
