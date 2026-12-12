#!/usr/bin/env python3
"""Compare region clustering methods on saved dataset results."""

import csv
import hashlib
import itertools
import json
import subprocess
import tempfile
from pathlib import Path

import click
import numpy as np
import yaml
from hydra_python.evaluation.region_results import (
    RegionEvaluation,
    evaluator_fingerprint,
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_config(path):
    settings = yaml.safe_load(path.read_text())
    required = {
        "results",
        "output",
        "executable",
        "min_region_nodes",
        "repeats",
        "cases",
    }
    missing = required - settings.keys()
    if missing:
        raise ValueError(f"Missing benchmark settings: {sorted(missing)}")

    if any(settings[key] < 1 for key in ("min_region_nodes", "repeats")):
        raise ValueError("Minimum region size and repeats must be positive")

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
                np.mean(
                    [row[key]["place_semantic_accuracy"] or 0.0 for row in training]
                ),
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


def run(settings, scenes=None):
    output = Path(settings["output"])
    output.mkdir(parents=True, exist_ok=True)
    executable = Path(settings["executable"]).resolve()
    library = executable.parent.parent / "libhydra.so"
    binaries = dict(executable=digest(executable), hydra=digest(library))
    definitions = cases(settings)
    records, inputs = {}, {}
    with tempfile.TemporaryDirectory(prefix="hydra-regions-") as temporary:
        for directory in settings["results"]:
            evaluation = RegionEvaluation(directory)
            scene = evaluation.task["scene"]["scene_id"]
            if scenes and scene not in scenes:
                continue

            if scene in records:
                raise ValueError(f"Duplicate benchmark scene: {scene}")

            if not evaluation.names:
                raise ValueError(
                    "Clustering comparisons require saved region query embeddings"
                )

            numeric = frozen_inputs(evaluation)
            raw = json.dumps(numeric).encode()
            inputs[scene] = hashlib.sha256(raw).hexdigest()
            native_input = Path(temporary) / "input.json"
            native_input.write_bytes(raw)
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
                clusters = [
                    dict(
                        id=index,
                        nodes=cluster["nodes"],
                        category=evaluation.names[cluster["label"]],
                    )
                    for index, cluster in enumerate(prediction["clusters"])
                ]
                report, _ = evaluation.score(clusters)
                records[scene][name] = {
                    **report["hovsg_overlap"],
                    "place_semantic_accuracy": report["place_semantic_accuracy"],
                    "gt_room_accuracy": report["gt_room_semantics"]["accuracy"],
                    "floor_point_coverage": report["reference_coverage"],
                    "runtime_ms": prediction["runtime_ms"],
                    "runtime_iqr_ms": float(
                        np.subtract(
                            *np.percentile(prediction["runtime_samples_ms"], [75, 25])
                        )
                    ),
                }

            print(f"{scene}: evaluated {len(definitions)} cases", flush=True)

    if not records:
        raise ValueError("No saved results selected")

    held_out = {}
    if len(records) > 1:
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
        metrics_sha256=evaluator_fingerprint(),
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
        means = {}
        for key in (
            "f1",
            "place_semantic_accuracy",
            "runtime_ms",
            "floor_point_coverage",
        ):
            samples = [row[key] for row in values if row[key] is not None]
            means[key] = np.mean(samples) if samples else None

        labels = (
            f"{means['place_semantic_accuracy']:.2%}"
            if means["place_semantic_accuracy"] is not None
            else "unavailable"
        )
        print(
            f"{name}: F1 {means['f1']:.2%}, labels {labels}, "
            f"{means['runtime_ms']:.2f} ms, coverage {means['floor_point_coverage']:.2%}"
        )


def frozen_inputs(evaluation):
    """Export only saved production features and graph edges to the native runner."""
    nodes = evaluation.nodes
    return dict(
        ids=[node.id.value for node in nodes],
        edges=[
            [edge.source, edge.target]
            for edge in evaluation.graph.get_layer("PLACES").edges
        ],
        embeddings=[
            np.asarray(node.attributes.semantic_feature).reshape(-1).tolist()
            for node in nodes
        ],
        kappas=[
            float(np.asarray(node.attributes.feature_concentration).reshape(-1)[0])
            if np.asarray(node.attributes.feature_concentration).size
            else 0.0
            for node in nodes
        ],
        queries=evaluation.queries.tolist(),
        names=evaluation.names,
    )


@click.command()
@click.argument("config", type=click.Path(exists=True, path_type=Path))
@click.option("--scene", multiple=True)
def main(config, scene):
    """Compare clustering methods on saved dataset results listed in CONFIG."""
    run(load_config(config), scene)


if __name__ == "__main__":
    main()
