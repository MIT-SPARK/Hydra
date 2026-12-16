"""Verify GT priority and admission limits without using the corpus ledger."""

import json

import corpus
import run


def _ledger(tmp_path, monkeypatch, rows):
    monkeypatch.setattr(corpus, "ROOT", tmp_path)
    monkeypatch.setattr(run, "ROOT", tmp_path)
    with corpus.connect() as connection:
        connection.execute(
            "CREATE TABLE jobs(id TEXT PRIMARY KEY,dataset TEXT,mode TEXT,priority INTEGER,status TEXT DEFAULT 'pending',attempts INTEGER DEFAULT 0,gpu INTEGER,role TEXT,started TEXT,finished TEXT,error TEXT)"
        )
        connection.executemany(
            "INSERT INTO jobs(id,dataset,mode,priority) VALUES(?,?,?,?)", rows
        )


def test_gt_barrier(tmp_path, monkeypatch):
    _ledger(
        tmp_path,
        monkeypatch,
        [("gt", "mp3d", "annotations", 99), ("model", "mp3d", "learned", 0)],
    )
    assert run._claim(0)["id"] == "gt"
    assert run._claim(1) is None
    assert run._claim(0, extra=True) is None
    with corpus.connect() as connection:
        connection.execute("UPDATE jobs SET status='complete' WHERE id='gt'")

    assert run._claim(1)["id"] == "model"


def test_six_gt_slots(tmp_path, monkeypatch):
    rows = [("mp", "mp3d", "annotations", 0), ("hm", "hm3d", "annotations", 1)]
    rows += [
        (f"recorded{i}", "scannet" if i % 2 == 0 else "3rscan", "annotations", 10 + i)
        for i in range(8)
    ]
    _ledger(tmp_path, monkeypatch, rows)
    assert run._claim(0)["id"] == "mp"
    assert run._claim(1)["id"] == "hm"
    for gpu in (0, 1):
        for _ in range(2):
            assert run._claim(gpu, extra=True)["dataset"] in ("scannet", "3rscan")

        assert run._claim(gpu, extra=True) is None
        assert run._claim(gpu) is None

    with corpus.connect() as connection:
        assert (
            connection.execute(
                "SELECT COUNT(*) FROM jobs WHERE status='running'"
            ).fetchone()[0]
            == 6
        )
        assert (
            connection.execute(
                "SELECT COUNT(*) FROM jobs WHERE role='extra GT' AND dataset IN ('mp3d','hm3d')"
            ).fetchone()[0]
            == 0
        )


def test_learned_gpu_limit(tmp_path, monkeypatch):
    _ledger(
        tmp_path, monkeypatch, [(f"model{i}", "3rscan", "learned", i) for i in range(3)]
    )
    assert run._claim(0)["id"] == "model0"
    assert run._claim(0) is None
    assert run._claim(1)["id"] == "model1"
    assert run._claim(1) is None


def test_extra_waits_for_warmup(tmp_path, monkeypatch):
    _ledger(
        tmp_path,
        monkeypatch,
        [("gt", "mp3d", "annotations", 0), ("extra", "scannet", "annotations", 1)],
    )
    run._claim(0)
    resources = {"available_ram_gib": 52, "load": 0, "gpu_free_mib": {0: 6000}}
    assert not run._admit(0, True, resources)
    path = tmp_path / "jobs/gt/progress.json"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({"frames_encoded": 100}))
    assert run._admit(0, True, resources)
    run._claim(0, extra=True)
    assert not run._admit(0, True, resources)
