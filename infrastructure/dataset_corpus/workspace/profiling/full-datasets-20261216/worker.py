"""Generate and validate one complete scene using frozen final settings."""

import copy
import fcntl
import json
import subprocess
import sys
import time
import traceback
from functools import partial
from pathlib import Path
from zipfile import BadZipFile

import hydra_python.datasets.runner as runner
import yaml
from corpus import (
    ROOT,
    WORKSPACE,
    InputUnavailable,
    atomic_json,
    connect,
    digest,
    update_job,
)
from hydra_python.datasets.artifacts import graph_paths, load_result, validate_result
from hydra_python.datasets.models import ImageEncoder
from hydra_python.datasets.runner import run_task
from hydra_python.datasets.tasks import task_id
from hydra_python.evaluation.timing import collect_timing_info


class ProgressEncoder(ImageEncoder):
    def __init__(self, config, progress_path, current_task):
        super().__init__(config)
        self.progress_path = progress_path
        self.current_task = current_task
        self.frames = 0

    def __call__(self, rgb):
        feature = super().__call__(rgb)
        self.frames += 1
        if self.frames == 1 or self.frames % 100 == 0:
            atomic_json(
                self.progress_path,
                {"task_id": self.current_task, "frames_encoded": self.frames},
            )
            print("FRAMES_ENCODED", self.frames, flush=True)

        return feature


def _check_software(metadata):
    for name, expected in metadata["sources"].items():
        actual = subprocess.check_output(
            ["git", "-C", str(WORKSPACE / "src" / name), "rev-parse", "HEAD"], text=True
        ).strip()
        if actual != expected:
            raise RuntimeError(
                "SOFTWARE_CHANGED: "
                + name
                + " checkout differs from frozen generation sources"
            )

    for name, expected in metadata["native_libraries"].items():
        library = WORKSPACE / "install" / name / "lib" / ("lib" + name + ".so")
        if not library.exists() or digest(library) != expected:
            raise RuntimeError(
                "SOFTWARE_CHANGED: installed " + name + " library differs"
            )

    for path, expected in metadata.get("model_files", {}).items():
        if not Path(path).exists():
            raise RuntimeError("SOFTWARE_CHANGED: model artifact is missing: " + path)

        stat = Path(path).stat()
        if (
            stat.st_size != expected["size"] or stat.st_mtime_ns != expected["mtime_ns"]
        ) and digest(path) != expected["sha256"]:
            raise RuntimeError("SOFTWARE_CHANGED: model artifact differs: " + path)


def _tasks(job, profile, metadata):
    source = job["scene"]
    options = copy.deepcopy(profile["datasets"][0]["options"])
    for name in ("labels", "instances"):
        if options.get(name):
            options[name] = options[name].format(scene_id=source["scene_id"])

    if source["dataset"] in ("mp3d", "hm3d"):
        from routes import scenes_for

        options.pop("trajectory", None)
        if not source["gt_ready"]:
            options["annotation_depth_tolerance_m"] = 0.0
            options["category_mapping"] = {}

        scenes = scenes_for(job, options)
    else:
        scenes = [
            {
                "dataset": source["dataset"],
                "path": source["path"],
                "scene_id": source["scene_id"],
                "options": options,
            }
        ]

    tasks = []
    for scene in scenes:
        task = {
            "scene": scene,
            "hydra": copy.deepcopy(profile["hydra"]),
            "semantics": copy.deepcopy(profile["semantics"][0]),
            "labelspace": copy.deepcopy(profile["labelspace"]),
            "embeddings": copy.deepcopy(profile["embeddings"]),
            "provenance": {
                "corpus_job_id": job["id"],
                "profile": job["profile"],
                "profile_sha256": job["profile_sha256"],
                "sources": metadata["sources"],
                "native_library_sha256": metadata["native_libraries"],
                "input_scope": "Complete recorded sequence with prepared stride"
                if source["dataset"] not in ("mp3d", "hm3d")
                else "Whole connected-island coverage route",
                "gt_available": source["gt_ready"],
            },
        }
        task["backend"] = copy.deepcopy(profile["backend"])
        trajectory = scene["options"].get("trajectory", {})
        if trajectory.get("poses"):
            task["provenance"]["trajectory_sha256"] = digest(trajectory["poses"])

        task["provenance"]["model_sha256"] = {
            path: row["sha256"] for path, row in metadata.get("model_files", {}).items()
        }
        task["task_id"] = task_id(task)
        tasks.append(task)

    return tasks


def _inspect(task, frontend, directory):
    result = validate_result(frontend)
    backend_result = validate_result(directory)
    assert result["graph_stage"] == "frontend"
    assert backend_result["graph_stage"] == "backend"
    assert json.loads((frontend / "task.json").read_text()) == task
    timing = collect_timing_info(frontend)
    assert not any(name.startswith("backend/") for name in timing)
    assert len(collect_timing_info(directory)["backend/region_clustering"]) == 1
    assert len(timing["active_window/all"]) == result["frames_processed"]
    assert len(timing["frontend/spin"]) == len(timing["active_window/extract_output"])
    pipeline = json.loads((frontend / "pipeline.json").read_text())
    assert pipeline["backend"] == {"type": ""}
    assert pipeline["frontend"]["no_packet_collation"]
    assert (
        pipeline["frontend"]["max_input_queue_size"]
        == pipeline["active_window"]["max_input_queue_size"]
        == 5
    )
    graph = load_result(directory)
    places = graph.get_layer("PLACES").num_nodes()
    if not places:
        raise ValueError("No traversability places were generated")

    for room in graph.get_layer("ROOMS").nodes:
        heights = [
            graph.get_node(child).attributes.position[2] for child in room.children()
        ]
        if heights:
            assert max(heights) - min(heights) <= 0.75001

    counts = {
        name.lower(): graph.get_layer(name).num_nodes()
        for name in ("PLACES", "OBJECTS", "ROOMS")
    }
    warnings = ["no_" + name for name in ("objects", "rooms") if not counts[name]]
    graph_path, _ = graph_paths(directory)
    return {
        "task_id": task["task_id"],
        "backend_task_id": backend_result["task_id"],
        "dataset": task["scene"]["dataset"],
        "scene_id": task["scene"]["scene_id"],
        "mode": "annotations"
        if task["semantics"]["type"] == "annotations"
        else "learned",
        "island": task["scene"]["options"].get("trajectory", {}).get("island"),
        "graph": str(graph_path),
        "directory": str(directory),
        "frontend_directory": str(frontend),
        "frontend_graph": str(frontend / "frontend/dsg.sparkdsg"),
        "frames": result["frames_processed"],
        "map_packets": len(timing["active_window/extract_output"]),
        "frontend_packets": len(timing["frontend/spin"]),
        "counts": counts,
        "warnings": warnings,
        "graph_sha256": digest(graph_path),
        "duration_s": result["duration_s"],
        "backend_duration_s": backend_result["duration_s"],
    }


def _run_graph(job_id, index):
    directory = ROOT / "jobs" / job_id
    task = [
        json.loads(line)
        for line in (directory / "tasks.jsonl").read_text().splitlines()
    ][index]
    assert task_id(task) == task["task_id"]
    try:
        _check_software(json.loads((ROOT / "metadata.json").read_text()))
    except RuntimeError:
        traceback.print_exc()
        sys.exit(73)
    runner.ImageEncoder = partial(
        ProgressEncoder,
        progress_path=directory / "progress.json",
        current_task=task["task_id"],
    )
    try:
        mode = (
            "annotations" if task["semantics"]["type"] == "annotations" else "learned"
        )
        run_task(
            task,
            ROOT / "results" / task["scene"]["dataset"] / mode / "frontend",
            ROOT / "scratch" / job_id,
        )
    except (InputUnavailable, FileNotFoundError, BadZipFile) as error:
        atomic_json(
            directory / ("graph-" + str(index) + ".error.json"),
            {"message": str(error), "type": type(error).__name__},
        )
        traceback.print_exc()
        sys.exit(2)


def _run_backend(job_id, index):
    from hydra_python.datasets.backend import run_backend

    directory = ROOT / "jobs" / job_id
    task = [
        json.loads(line)
        for line in (directory / "tasks.jsonl").read_text().splitlines()
    ][index]
    try:
        _check_software(json.loads((ROOT / "metadata.json").read_text()))
    except RuntimeError:
        traceback.print_exc()
        sys.exit(73)

    mode = "annotations" if task["semantics"]["type"] == "annotations" else "learned"
    frontend = (
        ROOT
        / "results"
        / task["scene"]["dataset"]
        / mode
        / "frontend"
        / task["task_id"]
    )
    output = run_backend(
        frontend, ROOT / "results" / task["scene"]["dataset"] / mode / "backend"
    )
    atomic_json(directory / f"backend-{index}.json", {"directory": str(output)})


def main():
    """Run one locked scene job and commit a durable terminal result."""
    job_id = sys.argv[1]
    if len(sys.argv) > 2 and sys.argv[2] == "--graph":
        _run_graph(job_id, int(sys.argv[3]))
        return

    if len(sys.argv) > 2 and sys.argv[2] == "--backend":
        _run_backend(job_id, int(sys.argv[3]))
        return

    directory = ROOT / "jobs" / job_id
    directory.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    with (directory / "worker.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            with connect() as connection:
                row = connection.execute(
                    "SELECT * FROM jobs WHERE id=?", (job_id,)
                ).fetchone()

            job = json.loads(row["description"])
            metadata = json.loads((ROOT / "metadata.json").read_text())
            _check_software(metadata)
            profile_path = ROOT / "profiles" / job["profile"]
            assert digest(profile_path) == job["profile_sha256"]
            profile = yaml.safe_load(profile_path.read_text())
            manifest = directory / "tasks.jsonl"
            if manifest.exists():
                tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
            else:
                tasks = json.loads(json.dumps(_tasks(job, profile, metadata)))
                temporary = directory / "tasks.tmp"
                temporary.write_text("".join(json.dumps(task) + "\n" for task in tasks))
                temporary.replace(manifest)

            if not tasks:
                raise InputUnavailable("Scene has no eligible graph tasks")

            outputs = []
            for index, task in enumerate(tasks):
                assert task_id(task) == task["task_id"]
                print(
                    "RUN",
                    job["scene"]["dataset"],
                    job["scene"]["scene_id"],
                    job["mode"],
                    task["task_id"],
                    flush=True,
                )
                destination = (
                    ROOT
                    / "results"
                    / job["scene"]["dataset"]
                    / job["mode"]
                    / "frontend"
                    / task["task_id"]
                )
                if not destination.exists():
                    atomic_json(
                        directory / "progress.json",
                        {
                            "task_id": task["task_id"],
                            "stage": "starting_frontend",
                            "frames_encoded": 0,
                        },
                    )
                    process = subprocess.run(
                        [
                            sys.executable,
                            str(Path(__file__)),
                            job_id,
                            "--graph",
                            str(index),
                        ]
                    )
                    if process.returncode == 2:
                        error = json.loads(
                            (
                                directory / ("graph-" + str(index) + ".error.json")
                            ).read_text()
                        )
                        raise InputUnavailable(error["message"])

                    if process.returncode == 73:
                        raise RuntimeError(
                            "SOFTWARE_CHANGED: graph subprocess rejected the runtime"
                        )

                    process.check_returncode()

                progress_path = directory / "progress.json"
                progress = (
                    json.loads(progress_path.read_text())
                    if progress_path.exists()
                    else {}
                )
                atomic_json(
                    progress_path,
                    {**progress, "stage": "backend", "task_id": task["task_id"]},
                )
                print("BACKEND_ONCE", task["task_id"], flush=True)
                process = subprocess.run(
                    [
                        sys.executable,
                        str(Path(__file__)),
                        job_id,
                        "--backend",
                        str(index),
                    ]
                )
                if process.returncode == 73:
                    raise RuntimeError(
                        "SOFTWARE_CHANGED: backend subprocess rejected the runtime"
                    )

                process.check_returncode()
                backend = Path(
                    json.loads((directory / f"backend-{index}.json").read_text())[
                        "directory"
                    ]
                )
                outputs.append(_inspect(task, destination, backend))
                atomic_json(directory / "partial-results.json", outputs)
                with connect() as connection:
                    connection.execute(
                        "UPDATE jobs SET summary=? WHERE id=?",
                        (
                            json.dumps(
                                {
                                    "job_id": job_id,
                                    "outputs": outputs,
                                    "graphs_planned": len(tasks),
                                    "partial": True,
                                }
                            ),
                            job_id,
                        ),
                    )

            summary = {
                "job_id": job_id,
                "outputs": outputs,
                "worker_duration_s": time.monotonic() - started,
            }
            atomic_json(directory / "summary.json", summary)
            update_job(job_id, "complete", summary=summary)
            print(
                "COMPLETE", job["scene"]["scene_id"], len(outputs), "graphs", flush=True
            )
        except (InputUnavailable, FileNotFoundError, BadZipFile) as error:
            traceback.print_exc()
            update_job(job_id, "blocked_input", error=str(error))
            sys.exit(2)
        except BaseException as error:
            traceback.print_exc()
            update_job(job_id, "failed", error=str(error))
            sys.exit(73 if "SOFTWARE_CHANGED" in str(error) else 1)


if __name__ == "__main__":
    main()
