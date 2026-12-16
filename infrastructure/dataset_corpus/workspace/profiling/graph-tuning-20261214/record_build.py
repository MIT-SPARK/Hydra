"""Record the source revisions and native libraries used for graph generation."""

import hashlib
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from references import ROOT


def _digest(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for data in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(data)

    return digest.hexdigest()


sources = {
    name: subprocess.check_output(
        ["git", "-C", "src/" + name, "rev-parse", "HEAD"], text=True
    ).strip()
    for name in ["hydra", "khronos", "spark_dsg", "semantic_inference"]
}
paths = [
    Path("install/hydra/lib/libhydra.so"),
    Path("install/khronos/lib/libkhronos.so"),
]
metadata = {
    "recorded_utc": datetime.now(timezone.utc).isoformat(),
    "sources": sources,
    "libraries": {str(path.resolve()): _digest(path) for path in paths},
}
output = ROOT / ("build-" + sources["hydra"][:12] + ".json")
output.write_text(json.dumps(metadata, indent=2))
(ROOT / "build_revision.json").write_text(json.dumps(metadata, indent=2))
print(output, flush=True)
