#!/usr/bin/env python3
"""Compare region clustering methods on saved dataset results."""

import hashlib
import itertools
import json
import subprocess
import tempfile
from pathlib import Path

import click
import numpy as np
import pandas as pd
import yaml
from hydra_python.datasets.artifacts import write_json
from hydra_python.evaluation import evaluator_fingerprint
from hydra_python.evaluation.display import print_summary
from hydra_python.evaluation.region_results import RegionEvaluation


def _digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _load_config(path):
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


def _cases(settings):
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
    """Select each scene's case using only the other scenes' results."""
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


def _binaries(settings):
    executable = Path(settings["executable"]).resolve()
    return dict(
        executable=_digest(executable),
        hydra=_digest(executable.parent.parent / "libhydra.so"),
    )


def _predict(source, case, settings, identity):
    key = hashlib.sha256(
        json.dumps(dict(identity, case=case), sort_keys=True).encode()
    ).hexdigest()
    cache = Path(settings["output"]) / "predictions" / identity["scene"] / f"{key}.json"
    if cache.exists():
        return json.loads(cache.read_text())

    with tempfile.TemporaryDirectory(prefix="hydra-regions-") as temporary:
        config = Path(temporary) / "clustering.yaml"
        config.write_text(yaml.safe_dump(case["clustering"]))
        output = Path(temporary) / "prediction.json"
        command = [
            settings["executable"],
            str(source),
            str(output),
            "--config",
            str(config),
            "--repeats",
            str(settings["repeats"]),
            "--min-region-nodes",
            str(settings["min_region_nodes"]),
        ]
        if "kappa_max" in case:
            command += ["--kappa-max", str(case["kappa_max"])]

        subprocess.run(command, check=True)
        if _binaries(settings) != identity["binaries"]:
            raise RuntimeError(
                "Binaries changed during evaluation; rerun with a stable build"
            )

        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_bytes(output.read_bytes())

    return json.loads(cache.read_text())


def _score_case(evaluation, case, settings, identity):
    queries = dict(
        type="from_config",
        names=evaluation.names,
        embeddings=evaluation.queries.tolist(),
    )
    case = dict(case, clustering=dict(case["clustering"], queries=queries))
    prediction = _predict(
        evaluation.directory / "backend/dsg.sparkdsg", case, settings, identity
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
    lower, upper = np.percentile(prediction["runtime_samples_ms"], [25, 75])
    return {
        **report["hovsg_overlap"],
        "place_semantic_accuracy": report["place_semantic_accuracy"],
        "gt_room_accuracy": report["gt_room_semantics"]["accuracy"],
        "floor_point_coverage": report["reference_coverage"],
        "runtime_ms": prediction["runtime_ms"],
        "runtime_iqr_ms": float(upper - lower),
    }


def run(settings, scenes=None):
    """Compare cases on saved graphs, with optional held-out parameter selection."""
    output = Path(settings["output"])
    output.mkdir(parents=True, exist_ok=True)
    binaries = _binaries(settings)
    definitions = _cases(settings)
    records, inputs = {}, {}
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

        inputs[scene] = _digest(evaluation.directory / "backend/dsg.sparkdsg")
        identity = dict(
            scene=scene,
            input=inputs[scene],
            binaries=binaries,
            minimum=settings["min_region_nodes"],
            repeats=settings["repeats"],
        )
        records[scene] = {
            name: _score_case(evaluation, case, settings, identity)
            for name, case in definitions.items()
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
    _write_results(report, output)


def _write_results(report, output):
    records, held_out = report["records"], report["held_out"]
    write_json(output / "results.json", report)
    rows = []
    for scene, results in records.items():
        for name, metrics in results.items():
            selection = (
                "baseline" if name in report["settings"]["cases"] else "candidate"
            )
            rows.append(dict(scene=scene, case=name, selection=selection, **metrics))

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

    frame = pd.DataFrame(rows)
    frame.to_csv(output / "per_scene.csv", index=False)
    selected = frame.loc[frame["selection"] != "candidate"].copy()
    selected["comparison"] = np.where(
        selected["selection"] == "baseline", selected["case"], selected["selection"]
    )
    for name, group in selected.groupby("comparison", sort=False):
        scores = group[
            ["f1", "place_semantic_accuracy", "runtime_ms", "floor_point_coverage"]
        ].mean()
        print_summary(dict(scene=name, **scores.to_dict()))


@click.command()
@click.argument("config", type=click.Path(exists=True, path_type=Path))
@click.option("--scene", multiple=True)
def main(config, scene):
    """Compare clustering methods on saved dataset results listed in CONFIG."""
    run(_load_config(config), scene)


if __name__ == "__main__":
    main()
