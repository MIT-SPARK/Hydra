"""Verify experiment completeness, fixed inputs, binaries, models, and artifacts."""

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))

from evaluate import study_fingerprint
from hydra_python.datasets.artifacts import validate_result
from hydra_python.datasets.tasks import read_task
from hydra_python.evaluation.timing import processing_rates


def _hash(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    """Fail if any frozen comparison or controlled input check is incomplete."""
    verification = json.loads((ROOT / "verification.json").read_text())
    if verification["completed"] != verification["planned"]:
        raise RuntimeError("Some comparisons are incomplete")

    build = json.loads((PILOT / "build_revision.json").read_text())
    previous = json.loads((PILOT / "verification.json").read_text())
    for path, expected in {**build["libraries"], **previous["models"]}.items():
        if _hash(path) != expected:
            raise RuntimeError("Binary or model fingerprint changed: " + path)

    signatures = {}
    for index in range(verification["planned"]):
        task = read_task(ROOT / "tasks.jsonl", index)
        directory = ROOT / "results" / task["task_id"]
        result = validate_result(directory)
        if (
            processing_rates(directory)["active_window/all"]["count"]
            != result["frames_processed"]
        ):
            raise RuntimeError("The pipeline did not process every accepted frame")

        metrics = json.loads((directory / "study_metrics.json").read_text())
        if metrics["study_evaluator_sha256"] != study_fingerprint():
            raise RuntimeError("Study evaluator fingerprint differs across comparisons")

        if task["provenance"]["sources"] != build["sources"]:
            raise RuntimeError("Frozen task revision differs from the verified build")

        for path, expected in next(
            row
            for row in verification["artifacts"]
            if row["task_id"] == task["task_id"]
        )["files"].items():
            if _hash(directory / path) != expected:
                raise RuntimeError("Artifact changed after reporting: " + path)

        if task["semantics"]["type"] != "yoloe":
            continue

        stages = json.loads((directory / "detection_stages.json").read_text())
        visible = sorted(
            str(row["reference_id"])
            for row in metrics["objects"]["visible_diagnostics"]
        )
        evidence = {key: stages["objects"][key] for key in visible}
        key = (metrics["scene"], task["semantics"]["model"]["confidence_threshold"])
        signature = {
            "frames": result["frames_processed"],
            "visible_ids": visible,
            "evidence": evidence,
        }
        if key in signatures and signatures[key] != signature:
            raise RuntimeError(
                "Changing tracking settings changed the detection-stage inputs"
            )

        signatures[key] = signature

    verification.update(
        evaluator_sha256=study_fingerprint(),
        build=build,
        models=previous["models"],
        manifest_sha256=_hash(ROOT / "tasks.jsonl"),
        scripts={path.name: _hash(path) for path in ROOT.glob("*.py")},
        checks="All accepted frames processed; graphs and meshes validated; region height limits checked by report; native/model hashes match; detection evidence invariant across tracking settings",
    )
    (ROOT / "verification.json").write_text(json.dumps(verification, indent=2))
    print("ALL_FOLLOWUP_CHECKS_PASSED", verification["completed"], flush=True)


if __name__ == "__main__":
    main()
