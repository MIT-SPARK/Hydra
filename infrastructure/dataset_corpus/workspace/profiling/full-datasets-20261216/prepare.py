"""Freeze prepared settings and expand all available scenes into GT-first jobs."""

import hashlib
import json
import shutil
import subprocess

from corpus import ROOT, WORKSPACE, atomic_json, connect, digest, now


def main():
    """Create the complete immutable job list and runtime fingerprints."""
    inventory = json.loads((ROOT / "inventory.json").read_text())
    originals = WORKSPACE / "src/hydra/hydra/config/dataset_runs"
    profiles = {}
    for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
        for mode in ("annotations", "learned"):
            name = dataset + "-" + mode + ".yaml"
            destination = ROOT / "profiles" / name
            destination.parent.mkdir(exist_ok=True)
            if destination.exists():
                assert digest(destination) == digest(originals / name)
            else:
                shutil.copy2(originals / name, destination)

            profiles[name] = digest(destination)

    metadata = {
        "created": now(),
        "sources": {
            name: subprocess.check_output(
                ["git", "-C", str(WORKSPACE / "src" / name), "rev-parse", "HEAD"],
                text=True,
            ).strip()
            for name in ("hydra", "khronos", "semantic_inference", "spark_dsg")
        },
        "native_libraries": {
            name: digest(WORKSPACE / "install" / name / "lib" / ("lib" + name + ".so"))
            for name in ("hydra", "khronos")
        },
        "profiles": profiles,
        "inventory_sha256": digest(ROOT / "inventory.json"),
        "policy": "All GT-eligible scene jobs precede learned jobs. Missing annotations remain explicit exclusions. Disconnected Habitat islands >=5 m2 are separate graphs; each uses a frozen whole-island route rather than a pilot stair corridor. Frontend-only generation is followed by one backend graph update pass per saved frontend graph.",
        "minimum_free_bytes": 75 * 1024**3,
    }
    if (ROOT / "metadata.json").exists():
        previous = json.loads((ROOT / "metadata.json").read_text())
        metadata["created"] = previous["created"]
        assert all(previous[key] == value for key, value in metadata.items())
    else:
        atomic_json(ROOT / "metadata.json", metadata)

    jobs = []
    for dataset_index, dataset in enumerate(("scannet", "3rscan", "mp3d", "hm3d")):
        scenes = [scene for scene in inventory["scenes"] if scene["dataset"] == dataset]
        for scene_index, scene in enumerate(scenes):
            for mode in ("annotations", "learned"):
                if not scene["rgbd_ready"] or (
                    mode == "annotations" and not scene["gt_ready"]
                ):
                    continue

                job = {
                    "scene": scene,
                    "mode": mode,
                    "profile": dataset + "-" + mode + ".yaml",
                    "profile_sha256": profiles[dataset + "-" + mode + ".yaml"],
                    "priority": scene_index * 4 + dataset_index,
                }
                job["id"] = hashlib.sha256(
                    json.dumps(job, sort_keys=True, separators=(",", ":")).encode()
                ).hexdigest()
                jobs.append(job)

    content = "".join(json.dumps(job) + "\n" for job in jobs)
    manifest = ROOT / "jobs.jsonl"
    if manifest.exists():
        assert manifest.read_text() == content
    else:
        manifest.write_text(content)

    with connect() as connection:
        connection.execute("PRAGMA journal_mode=WAL")
        connection.execute(
            "CREATE TABLE IF NOT EXISTS jobs (id TEXT PRIMARY KEY,dataset TEXT,scene_id TEXT,mode TEXT,priority INTEGER,description TEXT,status TEXT DEFAULT 'pending',attempts INTEGER DEFAULT 0,gpu INTEGER,started TEXT,finished TEXT,error TEXT,summary TEXT,role TEXT)"
        )
        for job in jobs:
            connection.execute(
                "INSERT OR IGNORE INTO jobs(id,dataset,scene_id,mode,priority,description) VALUES(?,?,?,?,?,?)",
                (
                    job["id"],
                    job["scene"]["dataset"],
                    job["scene"]["scene_id"],
                    job["mode"],
                    job["priority"],
                    json.dumps(job),
                ),
            )

    excluded = [scene for scene in inventory["scenes"] if not scene["gt_ready"]]
    atomic_json(ROOT / "gt-exclusions.json", excluded)
    for mode in ("annotations", "learned"):
        print(
            mode,
            {
                dataset: sum(
                    job["mode"] == mode and job["scene"]["dataset"] == dataset
                    for job in jobs
                )
                for dataset in ("mp3d", "hm3d", "scannet", "3rscan")
            },
            flush=True,
        )


if __name__ == "__main__":
    main()
