"""Protect GT priority and recovery without touching the real job ledger."""

import fcntl

import corpus
import extra_worker
import run


def _ledger(tmp_path, monkeypatch):
    monkeypatch.setattr(corpus, "ROOT", tmp_path)
    monkeypatch.setattr(run, "ROOT", tmp_path)
    with corpus.connect() as connection:
        connection.execute(
            "CREATE TABLE jobs(id TEXT PRIMARY KEY,dataset TEXT,mode TEXT,priority INTEGER,status TEXT,attempts INTEGER DEFAULT 0,gpu INTEGER,started TEXT,finished TEXT,error TEXT)"
        )
        connection.execute(
            "INSERT INTO jobs(id,dataset,mode,priority,status) VALUES('gt','mp3d','annotations',99,'pending')"
        )
        connection.execute(
            "INSERT INTO jobs(id,dataset,mode,priority,status) VALUES('model','mp3d','learned',0,'pending')"
        )


def test_gt_precedes_learning(tmp_path, monkeypatch):
    _ledger(tmp_path, monkeypatch)
    assert run._claim(0)["id"] == "gt"
    assert run._claim(1) is None
    with corpus.connect() as connection:
        connection.execute("UPDATE jobs SET status='complete' WHERE id='gt'")

    assert run._claim(1)["id"] == "model"


def test_recovery_preserves_live_worker(tmp_path, monkeypatch):
    _ledger(tmp_path, monkeypatch)
    run._claim(0)
    with corpus.connect() as connection:
        connection.execute(
            "UPDATE jobs SET started='2020-01-01T00:00:00+00:00' WHERE id='gt'"
        )

    path = tmp_path / "jobs/gt/worker.lock"
    path.parent.mkdir(parents=True)
    with path.open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run._recover()
        with corpus.connect() as connection:
            assert (
                connection.execute("SELECT status FROM jobs WHERE id='gt'").fetchone()[
                    0
                ]
                == "running"
            )

    run._recover()
    assert run._claim(0)["id"] == "gt"


def test_extra_limits_recorded_gt(tmp_path, monkeypatch):
    _ledger(tmp_path, monkeypatch)
    with corpus.connect() as connection:
        connection.execute("UPDATE jobs SET status='running',gpu=0 WHERE id='gt'")
        connection.execute(
            "INSERT INTO jobs(id,dataset,mode,priority,status,gpu) VALUES('habitat','hm3d','annotations',0,'running',1)"
        )
        connection.execute(
            "INSERT INTO jobs(id,dataset,mode,priority,status) VALUES('recorded','3rscan','annotations',1,'pending')"
        )
        connection.execute(
            "INSERT INTO jobs(id,dataset,mode,priority,status) VALUES('second','scannet','annotations',2,'pending')"
        )

    assert extra_worker._claim(0)["id"] == "recorded"
    assert extra_worker._claim(0) is None
    assert extra_worker._claim(1)["id"] == "second"
    assert extra_worker._claim(1) is None
    with corpus.connect() as connection:
        connection.execute(
            "UPDATE jobs SET status='complete' WHERE id IN ('recorded','second')"
        )

    assert extra_worker._claim(0) is None
