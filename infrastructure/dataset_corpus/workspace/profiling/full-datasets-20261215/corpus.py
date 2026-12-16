"""Durable state for full-dataset graph generation."""

import hashlib
import json
import os
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[1]


def now():
    """Return an unambiguous UTC progress timestamp."""
    return datetime.now(timezone.utc).isoformat()


def digest(path):
    """Fingerprint an input without loading the complete file into memory."""
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(8 * 1024**2), b""):
            result.update(block)

    return result.hexdigest()


def atomic_json(path, value):
    """Publish one complete JSON progress record."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + "." + str(os.getpid()) + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def connect():
    """Open the local transactional job ledger."""
    connection = sqlite3.connect(ROOT / "jobs.sqlite3", timeout=60)
    connection.row_factory = sqlite3.Row
    connection.execute("PRAGMA busy_timeout=60000")
    return connection


def update_job(job_id, status, error=None, summary=None):
    """Record a worker's terminal result."""
    with connect() as connection:
        connection.execute(
            "UPDATE jobs SET status=?,error=?,summary=?,finished=? WHERE id=?",
            (
                status,
                error,
                json.dumps(summary) if summary is not None else None,
                now(),
                job_id,
            ),
        )


class InputUnavailable(RuntimeError):
    pass
