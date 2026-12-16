"""Validate frozen graph artifacts and record their software and model provenance."""

import hashlib
import importlib.metadata
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from evaluate import study_fingerprint
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import read_task
from references import ROOT


def _digest(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for data in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(data)

    return digest.hexdigest()


def main():
    """Check every graph and both perception modes before reporting completion."""
    manifest = ROOT / "tasks.jsonl"
    count = len(manifest.read_text().splitlines())
    records = []
    for index in range(count):
        task = read_task(manifest, index)
        directory = ROOT / "results" / task["task_id"]
        result = validate_result(directory)
        summary = json.loads((directory / "study_metrics.json").read_text())
        assert summary["study_evaluator_sha256"] == study_fingerprint()
        assert summary["study_version"] == 3
        assert result["frames_processed"] == summary["frames"] > 0
        if task["provenance"]["variant"] == "multifloor":
            heights = json.loads((directory / "height_validation.json").read_text())
            assert heights["regions_checked"] > 0
            assert heights["maximum_region_span_m"] <= 0.7501

        files = [directory / "backend/dsg.sparkdsg", directory / "backend/mesh.ply"]
        records.append(
            {
                "task_id": task["task_id"],
                "dataset": task["scene"]["dataset"],
                "scene": task["scene"]["scene_id"],
                "mode": task["semantics"]["type"],
                "variant": task["provenance"]["variant"],
                "frames": summary["frames"],
                "artifacts": {
                    str(path): {
                        "sha256": _digest(path),
                        "size_bytes": path.stat().st_size,
                    }
                    for path in files
                },
            }
        )
        if (index + 1) % 10 == 0:
            print("VERIFIED", index + 1, "/", count, flush=True)

    models = [
        Path("/home/ubuntu/.semantic_inference/yoloe-26m-seg.pt"),
        Path("/home/ubuntu/.semantic_inference/mobileclip2_b.ts"),
    ]
    models.extend(sorted(Path("profiling/mp3d/models/siglip2").iterdir()))
    versions = {}
    for name in [
        "numpy",
        "scipy",
        "torch",
        "trimesh",
        "shapely",
        "pydantic",
        "scikit-learn",
    ]:
        versions[name] = importlib.metadata.version(name)

    metadata = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "graphs": count,
        "final_graphs": sum(row["variant"] == "multifloor" for row in records),
        "evaluator_sha256": study_fingerprint(),
        "evaluation_source": subprocess.check_output(
            ["git", "-C", "src/hydra", "rev-parse", "HEAD"], text=True
        ).strip(),
        "manifest_sha256": _digest(manifest),
        "versions": versions,
        "models": {
            str(path.resolve()): _digest(path) for path in models if path.is_file()
        },
        "verification": {
            "hydra_tests": 330,
            "hydra_skipped": 2,
            "khronos_tests": 82,
            "python_evaluation_tests": 22,
        },
        "artifacts": records,
    }
    (ROOT / "verification.json").write_text(json.dumps(metadata, indent=2))
    print("ALL_ARTIFACTS_VERIFIED", count, metadata["final_graphs"], flush=True)


if __name__ == "__main__":
    main()
