"""Native footprints, independent room matches, and GT-room classification."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
import spark_dsg
from hydra_python.datasets.readers import discover
from hydra_python.datasets.tasks import plan
from hydra_python.evaluation.region_geometry import (
    Region,
    overlap_scores,
    place_footprint,
    region_overlaps,
)
from hydra_python.evaluation.region_results import RegionEvaluation


def _room(index, points, floor=0):
    return Region(
        index,
        "office",
        floor,
        np.asarray(points).reshape(-1, 2),
        floor * 3,
        floor * 3 + 2,
    )


def _add_room(graph, nodes, label=0):
    room = spark_dsg.NodeSymbol("R", 0).value
    attrs = spark_dsg.RoomNodeAttributes()
    attrs.semantic_label = label
    graph.add_node("ROOMS", room, attrs)
    for node in nodes:
        graph.insert_edge(room, node)


def _evaluation(tmp_path, floors=(0, 0)):
    graph = spark_dsg.SceneGraph()
    rooms = []
    for index, name in enumerate(("office", "bedroom")):
        attrs = spark_dsg.TravNodeAttributes()
        attrs.position = np.array([index * 2, 0, 1.0 + floors[index] * 3])
        attrs.radii = [0.5] * 4
        attrs.min_radius = 0.5
        attrs.max_radius = 0.5
        attrs.semantic_feature = np.eye(2)[index]
        graph.add_node("PLACES", index + 1, attrs)
        points = place_footprint(attrs)
        rooms.append(
            dict(
                id=index,
                category=name,
                floor_id=floors[index],
                min_height=floors[index] * 3,
                max_height=2 + floors[index] * 3,
                bev_region_points=np.column_stack(
                    (points[:, 0], np.zeros(len(points)), -points[:, 1])
                ).tolist(),
            )
        )

    reference = tmp_path / "scene_info.json"
    reference.write_text(json.dumps({"regions": rooms}))
    task = {
        "scene": {"dataset": "hm3d", "scene_id": "scene"},
        "evaluation": {"regions": {"reference": str(reference)}},
    }
    queries = {"names": ["office", "bedroom"], "embeddings": np.eye(2).tolist()}
    pipeline = {
        "backend": {
            "update_functors": {"regions": {"clustering": {"queries": queries}}}
        }
    }
    (tmp_path / "pipeline.json").write_text(json.dumps(pipeline))
    return RegionEvaluation(tmp_path, task=task, graph=graph)


def test_sparse_and_stacked_rooms():
    reference = [_room(1, [[0, 0], [1, 0]]), _room(2, [[0, 0]], 1)]
    scores, _ = overlap_scores(reference, [_room(3, [[0, 0]])])
    assert scores["precision"] == 1
    assert scores["recall"] == 0.25
    assert scores["area_weighted_recall"] == pytest.approx(1 / 3)


def test_split_and_merge_matching():
    first = _room(1, [[0, 0]])
    second = _room(2, [[1, 0]])
    combined = _room(3, [[0, 0], [1, 0]])
    split, _ = overlap_scores([combined], [first, second])
    merged, _ = overlap_scores([first, second], [combined])
    assert (split["precision"], split["recall"]) == (1, 0.5)
    assert (merged["precision"], merged["recall"]) == (0.5, 1)


def test_directional_point_density():
    # HOV-SG counts base points near the query, divided by query size.
    reference = [_room(1, [[0, 0], [0.06, 0]])]
    predicted = [_room(2, [[0.03, 0]])]
    recall, precision, _, _ = region_overlaps(reference, predicted)
    assert recall.tolist() == [[0.5]]
    assert precision.tolist() == [[1.0]]


def test_empty_and_extra_predictions():
    reference = [_room(1, [[0, 0]])]
    empty, _ = overlap_scores(reference, [])
    extra, _ = overlap_scores(reference, [_room(2, [[0, 0]]), _room(3, [[5, 5]])])
    assert empty["f1"] == 0
    assert extra["precision"] == 0.5
    assert extra["recall"] == 1


def test_native_radial_interpolation():
    attrs = SimpleNamespace(
        position=np.zeros(3), radii=np.array([1, 2, 1, 2]), min_radius=1, max_radius=2
    )
    points = place_footprint(attrs, 0.1)
    # At 45 degrees the interpolated radius is 1.5; a straight polygon excludes this cell.
    assert np.any(np.all(np.isclose(points, [1.05, 1.05]), axis=1))
    disk = place_footprint(SimpleNamespace(position=np.zeros(3), distance=1), 0.1)
    assert len(disk) > 0
    assert np.max(np.linalg.norm(disk, axis=1)) <= 1


def test_gt_labels_ignore_partition(tmp_path):
    evaluation = _evaluation(tmp_path)
    _add_room(evaluation.graph, [1, 2])
    report, _ = evaluation.score()
    assert report["gt_room_semantics"]["accuracy"] == 1
    assert report["place_semantic_accuracy"] == 0
    assert report["hovsg_overlap"]["precision"] == 0.5
    assert report["hovsg_overlap"]["recall"] == 1


def test_missing_features_count_as_errors(tmp_path):
    evaluation = _evaluation(tmp_path)
    evaluation.graph.get_node(2).attributes.semantic_feature = np.zeros(2)
    report, _ = evaluation.score()
    assert report["gt_room_semantics"]["accuracy"] == 0.5
    assert report["gt_room_semantics"]["feature_coverage"] == 0.5
    assert report["hovsg_overlap"]["recall"] == 0


def test_cross_floor_predictions_stay_intact(tmp_path):
    evaluation = _evaluation(tmp_path, floors=(0, 1))
    _add_room(evaluation.graph, [1, 2])
    report, samples = evaluation.score()
    assert report["cross_floor_regions"] == 1
    assert report["hovsg_overlap"]["predicted_regions"] == 1
    # The average height is between floors; no floor should silently claim it.
    assert report["hovsg_overlap"]["recall"] == 0
    assert samples["predicted_floors"].tolist() == ["None"]


def test_floor_bounds_override_tall_rooms(tmp_path):
    evaluation = _evaluation(tmp_path, floors=(0, 1))
    path = evaluation.reference_path
    data = json.loads(path.read_text())
    data["regions"][0]["max_height"] = 8
    data["levels"] = [dict(id=0, lower=0, upper=2), dict(id=1, lower=3, upper=5)]
    for point in data["regions"][1]["bev_region_points"]:
        point[0] -= 2

    evaluation.graph.get_node(2).attributes.position = np.array([0, 0, 4.0])
    path.write_text(json.dumps(data))
    evaluation = RegionEvaluation(
        tmp_path, task=evaluation.task, graph=evaluation.graph
    )
    _add_room(evaluation.graph, [2], label=2)
    report, _ = evaluation.score()
    assert report["hovsg_overlap"]["precision"] == 1
    assert report["hovsg_overlap"]["recall"] == 0.5
    assert report["gt_room_semantics"]["accuracy"] == 1


def test_tall_rooms_keep_floors(tmp_path):
    evaluation = _evaluation(tmp_path, floors=(0, 1))
    data = json.loads(evaluation.reference_path.read_text())
    data["regions"][0]["max_height"] = 6
    data["regions"][1]["max_height"] = 8
    for point in data["regions"][1]["bev_region_points"]:
        point[0] -= 2

    evaluation.graph.get_node(2).attributes.position = np.array([0, 0, 4.0])
    evaluation.reference_path.write_text(json.dumps(data))
    evaluation = RegionEvaluation(
        tmp_path, task=evaluation.task, graph=evaluation.graph
    )
    _add_room(evaluation.graph, [1], label=1)
    room = spark_dsg.NodeSymbol("R", 1).value
    attrs = spark_dsg.RoomNodeAttributes()
    attrs.semantic_label = 2
    evaluation.graph.add_node("ROOMS", room, attrs)
    evaluation.graph.insert_edge(room, 2)

    report, _ = evaluation.score()
    assert report["hovsg_overlap"]["f1"] == 1
    assert report["gt_room_semantics"]["accuracy"] == 1


def test_reference_hash_tracks_content(tmp_path):
    scene = tmp_path / "scene"
    scene.mkdir()
    (scene / "scene.json").write_text("{}")
    reference = tmp_path / "reference.json"
    reference.write_text("{}")
    config = {
        "datasets": [{"type": "prepared", "root": str(tmp_path)}],
        "evaluation": {"regions": {"reference": str(reference)}},
    }
    first = next(plan(config))
    reference.write_text('{"changed": true}')
    second = next(plan(config))
    assert first["task_id"] != second["task_id"]


def test_changed_reference_is_rejected(tmp_path):
    evaluation = _evaluation(tmp_path)
    evaluation.task["provenance"] = {
        "region_reference_sha256": evaluation.reference_hash
    }
    data = json.loads(evaluation.reference_path.read_text())
    data["regions"][0]["category"] = "kitchen"
    evaluation.reference_path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="changed since task planning"):
        RegionEvaluation(tmp_path, task=evaluation.task, graph=evaluation.graph)


def test_hm3d_flat_and_basis_discovery(tmp_path):
    scene = tmp_path / "00824-scene"
    scene.mkdir()
    (scene / "scene.glb").touch()
    (scene / "scene.semantic.glb").touch()
    assert [s.scene_id for s in discover("hm3d", tmp_path)] == [scene.name]
    (scene / "scene.basis.glb").touch()
    assert [s.scene_id for s in discover("hm3d", tmp_path)] == [scene.name]
