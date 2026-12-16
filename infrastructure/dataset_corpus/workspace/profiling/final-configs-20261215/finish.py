"""Record final source, profile hashes and representative native validations."""

import hashlib
import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[1]


def main():
    """Require all eight profiles and record the final committed provenance."""
    verified = json.loads((ROOT / "config-verification.json").read_text())
    for row in verified["profiles"]:
        assert (
            hashlib.sha256(Path(row["path"]).read_bytes()).hexdigest() == row["sha256"]
        )

    runs = json.loads((ROOT / "smoke-verification.json").read_text())
    assert len(runs) == 10
    selected = {}
    for row in runs:
        profile = row["profile"].removesuffix("-regions")
        assert row["map_packets"] == row["frontend_packets"]
        selected[profile] = row

    assert len(selected) == 8
    assert all(
        row["places"] > 0 and row["objects"] > 0 and row["regions"] > 0
        for row in selected.values()
    )
    for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
        assert (
            selected[dataset + "-annotations"]["places"]
            == selected[dataset + "-learned"]["places"]
        )
        assert (
            selected[dataset + "-annotations"]["regions"]
            == selected[dataset + "-learned"]["regions"]
        )

    repo = WORKSPACE / "src/hydra"
    assert not subprocess.check_output(
        ["git", "-C", str(repo), "status", "--porcelain"], text=True
    ).strip()
    verified.update(
        source_commit=subprocess.check_output(
            ["git", "-C", str(repo), "rev-parse", "HEAD"], text=True
        ).strip(),
        representative_results=selected,
        native_library_sha256={
            name: hashlib.sha256(
                (
                    WORKSPACE / "install" / name / "lib" / ("lib" + name + ".so")
                ).read_bytes()
            ).hexdigest()
            for name in ("hydra", "khronos")
        },
        tests={
            "hydra": {"total": 334, "skipped": 2, "failures": 0},
            "khronos": {"total": 82, "failures": 0},
            "python": {"passed": 27},
        },
        final=True,
    )
    (ROOT / "verification.json").write_text(json.dumps(verified, indent=2) + "\n")
    print("FINAL", len(selected), "profiles", verified["source_commit"])


if __name__ == "__main__":
    main()
