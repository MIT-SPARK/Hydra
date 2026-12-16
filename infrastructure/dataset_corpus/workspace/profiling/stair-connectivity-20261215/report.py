"""Verify native stair experiments and publish their measured outcomes."""

import csv
import hashlib
import json
import subprocess
from pathlib import Path

import click
from hydra_python.datasets.artifacts import load_result, validate_result
from hydra_python.datasets.tasks import task_id
from hydra_python.evaluation.timing import collect_timing_info

ROOT = Path(__file__).resolve().parent


def _load(path):
    return json.loads(path.read_text()) if path.exists() else None


def _verify(task, directory):
    assert task_id(task) == task["task_id"]
    assert _load(directory / "task.json") == task
    result = validate_result(directory)
    timing = collect_timing_info(directory)
    assert len(timing["active_window/all"]) == result["frames_processed"]
    if task["hydra"]["frontend"].get("no_packet_collation"):
        assert len(timing["frontend/spin"]) == len(
            timing["active_window/extract_output"]
        )

    places = task["hydra"]["frontend"]["traversability_places"]
    assert places["estimator"]["type"] == "MultiSurfaceTraversabilityEstimator"
    graph = load_result(directory)
    assert graph.get_layer("PLACES").num_nodes() > 0
    for room in graph.get_layer("ROOMS").nodes:
        heights = [
            graph.get_node(child).attributes.position[2] for child in room.children()
        ]
        if heights:
            assert max(heights) - min(heights) <= 0.75001

    reuse = _load(directory / "generation_reuse.json")
    if reuse:
        source = ROOT / "results" / reuse["source_task_id"]
        assert (
            hashlib.sha256((source / "backend/dsg.sparkdsg").read_bytes()).hexdigest()
            == reuse["backend_graph_sha256"]
        )

    return {
        "frames": result["frames_processed"],
        "frontend_packets": len(timing["frontend/spin"]),
        "map_packets": len(timing["active_window/extract_output"]),
        "graph_sha256": hashlib.sha256(
            (directory / "backend/dsg.sparkdsg").read_bytes()
        ).hexdigest(),
    }


def _collect(tasks, superseded):
    rows = []
    for index, task in enumerate(tasks):
        row = {
            "index": index,
            "task_id": task["task_id"],
            "scene": task["scene"]["scene_id"],
            "dataset": task["scene"]["dataset"],
            "variant": task["provenance"]["variant"],
            "semantics": task["semantics"]["type"],
            "phase": task["provenance"].get("phase", "collated-screen"),
            "status": "pending",
        }
        if task["task_id"] in superseded:
            row.update(status="superseded", scored_as=superseded[task["task_id"]])
            rows.append(row)
            continue

        directory = ROOT / "results" / task["task_id"]
        study = _load(directory / "study_metrics.json")
        if study is None:
            rows.append(row)
            continue

        row.update(_verify(task, directory))
        row.update(
            status="verified",
            places=study["places"]["nodes"],
            floor_coverage=study["places"]["reference_coverage"],
            footprint_precision=study["places"]["footprint_precision"],
            regions=study["regions"]["regions"],
        )
        physical = _load(
            ROOT / "analysis" / (task["task_id"] + ".physical_coverage.json")
        )
        navigation = _load(ROOT / "analysis" / (task["task_id"] + ".json"))
        support = _load(ROOT / "analysis" / (task["task_id"] + ".mesh_support.json"))
        raw = _load(ROOT / "analysis" / (task["task_id"] + ".raw_connections.json"))
        if physical:
            row.update(
                physical_stair_coverage=physical["union"]["coverage"],
                observed_physical_stair_coverage=physical["union"]["observed_coverage"],
                observed_stair_fraction=physical["union"]["observed_fraction"],
                physical_areas=json.dumps(physical["areas"]),
            )

        if navigation:
            connections = navigation["floor_connections"]
            row.update(
                nav_expected_pairs=connections["expected_floor_connections"],
                nav_recovered_pairs=connections["recovered_floor_connections"],
                nav_unsupported_edges=navigation["unsupported_edge_fraction"],
            )

        if support:
            connections = support["floor_connections"]
            row.update(
                mesh_expected_pairs=connections["expected_floor_connections"],
                mesh_recovered_pairs=connections["recovered_floor_connections"],
                mesh_unsupported_edges=support["unsupported_edge_fraction"],
            )

        if raw:
            connections = raw["floor_connections"]
            row.update(
                raw_expected_pairs=connections["expected_floor_connections"],
                raw_recovered_pairs=connections["recovered_floor_connections"],
            )

        rows.append(row)

    return rows


def _write_report(rows, selected):
    finished = [row for row in rows if row["status"] == "verified"]
    commits = (
        subprocess.check_output(
            [
                "git",
                "-C",
                "src/hydra",
                "log",
                "--reverse",
                "--format=%h %s",
                "f441a6e1..HEAD",
            ],
            text=True,
        )
        .strip()
        .splitlines()
    )
    lines = [
        "# Stair coverage and connectivity",
        "",
        f"{len(finished)} native graph configurations verified; {sum(row['status'] == 'pending' for row in rows)} pending and {sum(row['status'] == 'superseded' for row in rows)} superseded evaluation record.",
        "",
        "Multi-surface traversability places are used throughout.",
        "Generation uses RGB-D and poses; floor/stair labels are retained for evaluation observations.",
        "The scene-mesh and navigation-mesh checks below are separate measurements, both retained.",
        "",
        "## Findings and fixes",
        "",
        "- Previously reachable surfaces now seed further growth when additional neighboring support appears after the robot moves away.",
        "- Multi-surface centers lie on support cells and footprint rays stop at the first exit from assigned cells, avoiding sparse angular-bin fallback on narrow treads.",
        "- Body clearance starts at a physical minimum height as well as a two-voxel surface margin; an 18 cm riser reproduced the old failure at 5 cm resolution while passing at 10 cm.",
        "- Empty navigation-ray intersections now return unsupported samples instead of raising an indexing error.",
        "- Offline runs disable packet collation so each map update and its pose reach clustering; older collated screens vary with scheduling and instrumentation and do not establish clean causal improvements.",
        "",
        "## Scoring definitions",
        "",
        "The original navigation metrics use the unchanged 20 cm vertical support check, with samples at most 10 cm apart along straight graph edges.",
        "Original navigation-area coverage and inclined-navigation coverage are retained in analysis.json and inclined_analysis.json.",
        "The inclined reference uses uniformly sampled navigable faces with rise/run >0.1, restricted to frozen route-derived stair areas.",
        "",
        "Navigation references sit above original rendered surfaces: the HM3D tuning scene's median/90th-percentile offsets are 14/27 cm, and the MP3D tuning scene's are 18/29 cm.",
        "Physical coverage projects those same reference samples onto upward-facing original scene-mesh faces within 40 cm, then checks place footprints at actual mesh heights with a 20 cm tolerance.",
        "Every original sample remains in the full denominator; unmatched projections count uncovered.",
        "Observed coverage is reported separately using saved floor/stair depth observations within 20 cm of the projected points.",
        "The union of stair areas avoids double-counting overlaps; individual areas remain in results.csv and physical_coverage.json.",
        "",
        "Mesh-supported connections require every edge sample to have original upward-facing scene-mesh support within 20 cm AND navigation eligibility within 40 cm.",
        "This diagnostic accounts for measured navigation height offsets while retaining actual geometry support; the original 20 cm navigation-only connectivity is also reported.",
        "These are geometric support checks on straight graph segments, rather than full robot-motion execution tests.",
        "",
        "## Current selected graphs",
        "",
        "The initial recipe was frozen before the first transfer scores (frozen_recipe.json).",
        "The first new MP3D scene was subsequently used for connection debugging and is no longer independent validation.",
        "A second transfer route was selected from deterministic hash-ranked geometry candidates before its graph scores were observed (transfer_route_2.json).",
        "",
    ]
    if selected:
        lines.extend(
            [
                "Two candidate recipes were frozen before scoring the second new house: recorded-agent fine mapping (final_recipe.json) and the connected coarse alternative (coarse_recipe.json).",
                "The original compact point-support recipe (frozen_recipe.json), frozen before either transfer house was scored, is also replayed on the second house without retuning its geometry settings.",
                "Replays on earlier scenes are tuning checks; only S9hNv5qa7GM remains independent validation.",
                "The fine profile uses each stored navigation agent's height (MP3D 1.5 m, HM3D 1.2 m), radius 10 cm and climb 20 cm.",
                "The coarse profile uses 10 cm mapping, 15 cm body radius, 1.2 m clearance, 25 cm clearance start and step limit, and slope limit 1.",
                "Both use 30 cm compact regions, a one-height-bin span and lossless ordered frontend updates.",
                "These settings and observation sweeps are candidates, not a claim of universally recovered collision-free stair routes.",
                "",
                "| Scene | Variant | Observed physical stair coverage | Full physical stair coverage | Mesh floor pairs | Original nav floor pairs | Raw graph floor pairs |",
                "|---|---|---:|---:|---:|---:|---:|",
            ]
        )
        ids = set(selected.get("task_ids", []))
        for row in finished:
            if row["task_id"] not in ids:
                continue

            coverage = row.get("observed_physical_stair_coverage")
            full = row.get("physical_stair_coverage")
            lines.append(
                f"| {row['scene']} | {row['variant']} | {coverage:.3f} | {full:.3f} | {row.get('mesh_recovered_pairs')}/{row.get('mesh_expected_pairs')} | {row.get('nav_recovered_pairs')}/{row.get('nav_expected_pairs')} | {row.get('raw_recovered_pairs')}/{row.get('raw_expected_pairs')} |"
            )

        lines.extend(
            [
                "",
                "Raw floor-pair recovery means that at least one associated node from each level shares a graph component; it does not require the specific route endpoints to connect.",
                "On VzqfbhrpDEA, the recorded-agent fine profile still disconnects the actual lower/upper route anchors even though raw floor-pair recovery is 1/1.",
                "The coarse candidate connects those anchors, but its path still has segments failing strict physical/navigation support.",
                "The stricter checks were preserved: a separate 5 cm contact-area sensitivity test also failed to recover this floor pair.",
                "Height offsets and scan holes explain some rejected samples, but do not establish that every rejected edge is safe.",
                "Coverage gains therefore do not close the remaining supported-path problem.",
                "This investigation covers MP3D and HM3D; stair transfer to ScanNet and 3RScan has not been evaluated in this phase.",
                "Learned/annotation replays test place independence from semantic inference; they are not learned object quality results.",
            ]
        )
        lines.extend(
            [
                "",
                "## Settings to retain",
                "",
                "Use recommended-places.yaml for coverage-oriented point-support topology with the original compact recipe.",
                "It contains geometry overrides to merge into an existing full task; it deliberately omits the experiment's unrelated object settings.",
                "Its zero lateral clearance radius is not a robot-body clearance guarantee; the inherited slope limit 3 permits diagonal support rises up to about 42 cm at 10 cm resolution.",
                "On the fresh S9hNv5qa7GM route, this original recipe achieved 98.1% observed and 94.3% full stair coverage, with its floor pair recovered under both support checks.",
                "The coarse-connected-places.yaml alternative adds a 15 cm clearance radius, a physical 25 cm clearance start, and slope limit 1.",
                "It achieved 96.8% observed and 93.0% full stair coverage on S9hNv5qa7GM, with its floor pair recovered under both support checks and identical annotation/learned place scores.",
                "It regressed HM3D tuning connectivity, so it is not a universal replacement for the point-support recipe.",
                "Reject the fine-agent-places.yaml profile as a default: its full-route coverage and supported connections regressed despite 96.9% observed coverage on VzqfbhrpDEA.",
                "The added side/down observations improve coverage but can change clustering and connectivity; MP3D compact-only recovered 3/3 mesh floor pairs while its augmented replay recovered 2/3.",
                "Per-scene best results are diagnostic choices from the comparison, not evidence that one frozen preset recovers every scene.",
                "Fresh transfer routes inspect a stair corridor rather than exploring the entire house; their whole-building floor coverage must not be read as a full-scene exploration result.",
            ]
        )
    else:
        lines.append(
            "Final selection is pending completion of the connection investigation."
        )

    lines.extend(
        [
            "",
            "## Source and verification",
            "",
            *["- " + commit for commit in commits],
            "",
            "The latest native suites contain 333 Hydra tests (2 skipped) and 82 Khronos tests, with no failures.",
            "The Python geometry/evaluation suite has 10 passing tests.",
            "Builds used colcon, RelWithDebInfo, ccache and symlink installation from fresh shells with only the ROS underlay sourced.",
            "Native artifact validation, accepted-input counts, lossless frontend packet counts, positive place populations and the 0.75 m room-child height-span limit are checked by report.py.",
            "",
            "One HM3D graph was rescored after adding its missing evaluation-only region reference; generation inputs stayed identical and the copied native graph hash is verified (generation_reuse.json).",
            "The original task and failure log are preserved; superseded_tasks.json identifies the corrected evaluation record.",
            "",
            "## Artifacts and reproduction",
            "",
            "- [All experiment scores](results.csv)",
            "- [Original navigation diagnostics](analysis.json)",
            "- [Inclined navigation diagnostics](inclined_analysis.json)",
            "- [Physical stair coverage](physical_coverage.json)",
            "- [Original-mesh support checks](mesh_support.json)",
            "- [Connection-path comparison](connection-paths.png)",
            "- [Settings](recommended-places.yaml)",
            "",
            "Each results/<task_id> directory contains its task, pipeline settings, native backend/dsg.sparkdsg, mesh, image store and timing logs.",
            "Task provenance records native source commits and, for the controlled phases, installed library SHA-256 values.",
            "The auxiliary StairAudit output sink records support state and region assignments; its sources are in audit_plugin/ and its original hashes are recorded in audit_revision.json.",
            "The YAML contains mapping settings; the Habitat observation sweep is a separate trajectory recipe with exact poses retained in tasks.jsonl and *.stair-sweep.txt.",
            "",
            "Resume generation with `bash profiling/graph-tuning-20261214/env.sh profiling/stair-connectivity-20261215/run.py`.",
            "Regenerate diagnostics with analyze.py, slope_analysis.py, physical_coverage.py and mesh_support.py through that environment script, then run report.py --final.",
        ]
    )
    (ROOT / "REPORT.md").write_text("\n".join(lines) + "\n")


@click.command()
@click.option(
    "--final",
    is_flag=True,
    help="Require every active task and its diagnostics to be complete.",
)
def main(final):
    """Validate graphs and export a transparent experiment report."""
    tasks = [
        json.loads(line) for line in (ROOT / "tasks.jsonl").read_text().splitlines()
    ]
    superseded = _load(ROOT / "superseded_tasks.json") or {}
    rows = _collect(tasks, superseded)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (ROOT / "results.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    _write_report(rows, _load(ROOT / "final_selection.json"))
    active = [row for row in rows if row["status"] != "superseded"]
    if final:
        assert all(row["status"] == "verified" for row in active)
        assert all(
            "mesh_expected_pairs" in row
            and "physical_stair_coverage" in row
            and "nav_expected_pairs" in row
            for row in active
        )

    (ROOT / "verification.json").write_text(
        json.dumps(
            {
                "verified": sum(row["status"] == "verified" for row in active),
                "active_tasks": len(active),
                "superseded": superseded,
                "manifest_sha256": hashlib.sha256(
                    (ROOT / "tasks.jsonl").read_bytes()
                ).hexdigest(),
                "final": final,
            },
            indent=2,
        )
        + "\n"
    )
    print(
        "VERIFIED", sum(row["status"] == "verified" for row in active), "/", len(active)
    )


if __name__ == "__main__":
    main()
