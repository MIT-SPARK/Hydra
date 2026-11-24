#!/usr/bin/env python3
"""Compare region clustering methods on prepared HM3D scenes."""

import argparse
import csv
import hashlib
import itertools
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import yaml
from hm3d import SCENES
from metrics import evaluate, prepare_evaluation


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_config(path):
    settings = yaml.safe_load(path.read_text())
    required = {
        "dataset",
        "hovsg",
        "observations",
        "output",
        "executable",
        "places",
        "camera_height_m",
        "frame_stride",
        "min_region_nodes",
        "repeats",
        "cases",
    }
    missing = required - settings.keys()
    if missing:
        raise ValueError(f"Missing benchmark settings: {sorted(missing)}")

    if settings["places"] not in ("gvd", "traversability"):
        raise ValueError("places must be gvd or traversability")

    if any(
        settings[key] < 1 for key in ("frame_stride", "min_region_nodes", "repeats")
    ):
        raise ValueError(
            "Frame stride, minimum region size, and repeats must be positive"
        )

    return settings


def cases(settings):
    result = dict(settings["cases"])
    for group, sweep in settings.get("sweeps", {}).items():
        keys = list(sweep["grid"])
        for index, values in enumerate(
            itertools.product(*(sweep["grid"][key] for key in keys))
        ):
            parameters = dict(zip(keys, values))
            cap = parameters.pop("kappa_max", None)
            name = f"{group}_{index:03}"
            if name in result:
                raise ValueError(f"Duplicate case: {name}")

            result[name] = dict(
                group=group, clustering=dict(sweep["clustering"], **parameters)
            )
            if cap is not None:
                result[name]["kappa_max"] = cap

    if not result:
        raise ValueError("Supply at least one baseline or sweep")

    return result


def select_leave_one_out(records, candidates):
    selected = {}
    for held_out in records:
        training = [rows for scene, rows in records.items() if scene != held_out]
        best = max(
            candidates,
            key=lambda key: (
                np.mean([row[key]["f1"] for row in training]),
                np.mean([row[key]["place_semantic_accuracy"] for row in training]),
                -np.mean([row[key]["runtime_ms"] for row in training]),
                key,
            ),
        )
        selected[held_out] = dict(case=best, metrics=records[held_out][best])

    return selected


def predict(source, input_hash, case, settings, binaries, cache_dir, temporary):
    executable = Path(settings["executable"]).resolve()
    library = executable.parent.parent / "libhydra.so"
    identity = dict(
        input=input_hash,
        binaries=binaries,
        case=case,
        minimum=settings["min_region_nodes"],
        repeats=settings["repeats"],
    )
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    cache = cache_dir / f"{key}.json"
    cache.parent.mkdir(parents=True, exist_ok=True)
    if not cache.exists():
        (temporary / "clustering.yaml").write_text(yaml.safe_dump(case["clustering"]))
        pending = temporary / "prediction.json"
        command = [
            str(executable),
            str(source),
            str(pending),
            "--config",
            str(temporary / "clustering.yaml"),
            "--repeats",
            str(settings["repeats"]),
            "--min-region-nodes",
            str(settings["min_region_nodes"]),
        ]
        if "kappa_max" in case:
            command += ["--kappa-max", str(case["kappa_max"])]

        subprocess.run(command, check=True)
        if binaries != dict(executable=digest(executable), hydra=digest(library)):
            raise RuntimeError(
                "Binaries changed during evaluation; rerun with a stable build"
            )

        cache.write_bytes(pending.read_bytes())

    prediction = json.loads(cache.read_text())
    return prediction


def run(settings, scenes):
    root = Path(settings["output"])
    output = root / "comparison"
    output.mkdir(parents=True, exist_ok=True)
    executable = Path(settings["executable"]).resolve()
    library = executable.parent.parent / "libhydra.so"
    binaries = dict(executable=digest(executable), hydra=digest(library))
    definitions = cases(settings)
    records, inputs = {}, {}
    with tempfile.TemporaryDirectory(prefix="hydra-regions-") as temporary:
        for scene in scenes:
            source = root / "inputs" / f"{scene}.json"
            raw = source.read_bytes()
            data = json.loads(raw)
            inputs[scene] = hashlib.sha256(raw).hexdigest()
            # Freeze the native inputs once; masks and GT never enter the executable.
            native_input = Path(temporary) / "input.json"
            numeric = {
                key: data[key]
                for key in (
                    "ids",
                    "edges",
                    "embeddings",
                    "kappas",
                    "queries",
                    "names",
                    "statistics",
                )
                if key in data
            }
            native_input.write_text(json.dumps(numeric))
            workspace = prepare_evaluation(data)
            records[scene] = {}
            for name, case in definitions.items():
                prediction = predict(
                    native_input,
                    inputs[scene],
                    case,
                    settings,
                    binaries,
                    output / "predictions" / scene,
                    Path(temporary),
                )
                records[scene][name] = evaluate(data, prediction, workspace)

            print(f"{scene}: evaluated {len(definitions)} cases", flush=True)

    held_out = {}
    if len(scenes) > 1:
        for group in settings.get("sweeps", {}):
            candidates = [
                name for name, case in definitions.items() if case.get("group") == group
            ]
            held_out[group] = select_leave_one_out(records, candidates)

    report = dict(
        settings=settings,
        cases=definitions,
        inputs=inputs,
        binaries=binaries,
        metrics_sha256=digest(Path(__file__).with_name("metrics.py")),
        records=records,
        held_out=held_out,
    )
    write_results(report, output)


def write_results(report, output):
    records, held_out = report["records"], report["held_out"]
    (output / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    rows = [
        dict(
            scene=scene,
            case=name,
            selection="baseline"
            if name in report["settings"]["cases"]
            else "candidate",
            **metrics,
        )
        for scene, results in records.items()
        for name, metrics in results.items()
    ]
    for group, results in held_out.items():
        rows.extend(
            dict(
                scene=scene,
                case=entry["case"],
                selection=group + "_held_out",
                **entry["metrics"],
            )
            for scene, entry in results.items()
        )

    with (output / "per_scene.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summaries = {
        name: [records[scene][name] for scene in records]
        for name in report["settings"]["cases"]
    }
    summaries.update(
        {
            group + "_held_out": [entry["metrics"] for entry in results.values()]
            for group, results in held_out.items()
        }
    )
    for name, values in summaries.items():
        means = {
            key: np.mean([row[key] for row in values])
            for key in (
                "f1",
                "place_semantic_accuracy",
                "runtime_ms",
                "floor_point_coverage",
            )
        }
        print(
            f"{name}: F1 {means['f1']:.2%}, labels {means['place_semantic_accuracy']:.2%}, "
            f"{means['runtime_ms']:.2f} ms, coverage {means['floor_point_coverage']:.2%}"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--scene", choices=SCENES, action="append")
    args = parser.parse_args()
    run(load_config(args.config), args.scene or SCENES)


if __name__ == "__main__":
    main()
