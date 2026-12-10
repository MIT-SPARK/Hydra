"""Trajectory evaluation using evo; timestamps are seconds and poses map body to world."""

import numpy as np

from hydra_python.evaluation.config import TrajectoryConfig


def _evo():
    try:
        from evo.core import metrics, sync, trajectory
    except ImportError as error:
        raise ImportError(
            "Install hydra_python[evaluation] to evaluate trajectories"
        ) from error

    return metrics, sync, trajectory


def read_trajectory(path):
    """Read the first eight CSV columns as timestamp_ns,XYZ,WXYZ after a header."""
    _, _, trajectory = _evo()
    values = np.loadtxt(path, delimiter=",", skiprows=1, usecols=range(8), ndmin=2)
    if not values.size or not np.isfinite(values).all():
        raise ValueError(
            "Trajectory CSV requires eight finite columns: timestamp_ns,XYZ,WXYZ"
        )

    return trajectory.PoseTrajectory3D(
        timestamps=values[:, 0] / 1e9,
        positions_xyz=values[:, 1:4],
        orientations_quat_wxyz=values[:, 4:8],
    )


def graph_trajectory(graph, agent="a"):
    """Read timestamped poses from the selected graph agent partition."""
    _, _, trajectory = _evo()
    nodes = sorted(
        graph.get_layer(graph.get_layer_key("AGENTS").layer, ord(agent)).nodes,
        key=lambda node: node.attributes.timestamp,
    )
    rows = []
    for node in nodes:
        q = node.attributes.world_R_body
        rows.append(
            [
                node.attributes.timestamp.total_seconds(),
                *node.attributes.position,
                q.w,
                q.x,
                q.y,
                q.z,
            ]
        )

    values = np.asarray(rows).reshape(-1, 8)
    return trajectory.PoseTrajectory3D(
        timestamps=values[:, 0],
        positions_xyz=values[:, 1:4],
        orientations_quat_wxyz=values[:, 4:8],
    )


def trajectory_scores(prediction, reference, config=None):
    """Return aligned absolute pose errors and RMSE without modifying either input."""
    config = config if config is not None else TrajectoryConfig()
    metrics, sync, _ = _evo()
    if not prediction.num_poses or not reference.num_poses:
        raise ValueError("Trajectory evaluation requires nonempty trajectories")

    reference, prediction = sync.associate_trajectories(
        reference, prediction, max_diff=config.max_time_diff_s
    )
    transform = np.eye(4)
    if config.alignment == "se3":
        rotation, translation, _ = prediction.align(reference, correct_scale=False)
        transform[:3, :3] = rotation
        transform[:3, 3] = translation
    elif config.alignment == "origin":
        transform = prediction.align_origin(reference)

    result = {
        "alignment": config.alignment,
        "matched": prediction.num_poses,
        "timestamps_s": reference.timestamps.tolist(),
        "reference_T_prediction": transform.tolist(),
    }
    for name, relation in (
        ("translation", metrics.PoseRelation.translation_part),
        ("rotation", metrics.PoseRelation.rotation_angle_deg),
    ):
        error = metrics.APE(relation)
        error.process_data((reference, prediction))
        unit = "m" if name == "translation" else "deg"
        result[f"{name}_error_{unit}"] = error.error.tolist()
        result[f"{name}_rmse_{unit}"] = error.get_statistic(metrics.StatisticsType.rmse)

    return result
