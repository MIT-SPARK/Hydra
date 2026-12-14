"""Graph evaluation: objects, regions, navigation, timing, and trajectories."""

import hashlib
from pathlib import Path


def evaluator_fingerprint():
    """Identify the installed Python evaluation implementation."""
    identity = hashlib.sha256()
    for source in sorted(Path(__file__).parent.glob("*.py")):
        identity.update(source.name.encode())
        identity.update(source.read_bytes())

    return identity.hexdigest()
