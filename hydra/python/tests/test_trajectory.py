"""Test trajectory class."""

import sys

import numpy as np
from hydra_python.trajectory import Trajectory


def test_trajectory_manual():
    """Test that we can construction a trajectory of the right shape manually."""
    times = np.array([1, 2, 3, 4])
    poses = np.array(
        [
            [1, 2, 3, 1, 0, 0, 0],
            [2, 3, 4, 0, 1, 0, 0],
            [3, 4, 5, 0, 0, 1, 0],
            [4, 5, 6, 0, 0, 0, 1],
        ]
    )
    trajectory = Trajectory.from_flattened(times, poses)
    assert len(trajectory) == 4
    np.testing.assert_array_equal(trajectory.times, times)
    np.testing.assert_allclose(trajectory.poses, poses)


def test_csv_roundtrip_preserves_nanoseconds(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "pandas", None)
    times = np.array([1720000000000000001, 1720000000000000002], dtype=np.int64)
    poses = np.array([[1.25, 2, -3, 0, 0, 0, 1], [-2.5, 4, 6, 0, 0, 1, 0]])
    trajectory = Trajectory.from_flattened(times, poses)
    path = tmp_path / "poses.csv"
    trajectory.to_csv(path)
    loaded = Trajectory.from_csv(path)
    np.testing.assert_array_equal(loaded.times, times)
    np.testing.assert_allclose(loaded.poses, poses)
    assert path.read_text().splitlines()[0] == "timestamp_ns,tx,ty,tz,qx,qy,qz,qw"


def test_csv_named_columns_and_single_pose(tmp_path):
    path = tmp_path / "poses.csv"
    path.write_text(
        "unused,qw,time,z,y,x,qz,qy,qx\n9,1,1720000000000000001,3,2,1,0,0,0\n"
    )
    loaded = Trajectory.from_csv(
        path, time_col="time", pose_cols=["x", "y", "z", "qx", "qy", "qz", "qw"]
    )
    assert loaded[0][0] == 1720000000000000001
    np.testing.assert_allclose(loaded.poses, [[1, 2, 3, 0, 0, 0, 1]])
    saved = tmp_path / "renamed.csv"
    columns = ["x", "y", "z", "qx", "qy", "qz", "qw"]
    loaded.to_csv(saved, colnames=columns)
    reloaded = Trajectory.from_csv(saved, pose_cols=columns)
    np.testing.assert_array_equal(reloaded.times, loaded.times)
    np.testing.assert_allclose(reloaded.poses, loaded.poses)
