import json
from pathlib import Path

import hydra_python as hydra
import numpy as np
import pytest
from hydra_python.evaluation.object_results import (
    evaluate_object_result,
    observed_object_scores,
    scannet_reference,
)
from hydra_python.evaluation.objects import Object


def test_observed_geometry_distinguishes_hidden_extent_from_reconstruction_loss():
    reference = [Object.from_box(1, 3, [[0, 0, 0], [1, 1, 1]])]
    observations = {"1": [[0, 0, 0], [1, 1, 0]]}
    predictions = [Object.from_box(0, 3, [[0, 0, 0], [1.05, 1.05, 0.05]])]
    scores = observed_object_scores(predictions, reference, observations, 0.05)
    assert scores["full_extent"]["0.25"]["f1"] == 0
    assert scores["observed_extent"]["0.25"]["f1"] == 1


@pytest.fixture
def scannet_scene(tmp_path):
    root = tmp_path / "scene"
    root.mkdir()
    pytest.importorskip("trimesh")
    (root / "scene_vh_clean_2.ply").write_text(
        "ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n10 0 1\n11 1 2\n12 2 3\n13 3 4\n3 0 1 2\n"
    )
    (root / "scene_vh_clean_2.0.010000.segs.json").write_text(
        json.dumps({"segIndices": [10, 10, 20, 20]})
    )
    (root / "scene.aggregation.json").write_text(
        json.dumps(
            {
                "segGroups": [
                    {"objectId": 0, "label": "chair", "segments": [10]},
                    {"objectId": 1, "label": "wall", "segments": [20]},
                ]
            }
        )
    )
    categories = tmp_path / "categories.tsv"
    categories.write_text("raw_category\tnyu40id\nchair\t5\nwall\t1\n")
    return {
        "path": str(root),
        "scene_id": "scene",
        "dataset": "scannet",
        "options": {"category_file": str(categories)},
    }


def test_scannet_reference_uses_instance_ids_categories_and_native_mesh_frame(
    scannet_scene,
):
    objects = scannet_reference(scannet_scene, [5])
    assert len(objects) == 1
    assert objects[0].id == 1
    assert objects[0].label == 5
    np.testing.assert_array_equal(objects[0].box, [[10, 0, 1], [11, 1, 2]])


@pytest.fixture
def saved_scannet_result(scannet_scene, tmp_path):
    if hydra.BINDINGS_ERROR is not None:
        pytest.skip("Hydra bindings required")

    import spark_dsg

    output = tmp_path / "result"
    backend = output / "backend"
    backend.mkdir(parents=True)
    graph = spark_dsg.SceneGraph()
    attrs = spark_dsg.ObjectNodeAttributes()
    attrs.semantic_label = 5
    attrs.bounding_box = spark_dsg.BoundingBox(np.ones(3), np.array([10.5, 0.5, 1.5]))
    graph.add_node(spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", 0), attrs)
    graph.save(backend / "dsg.sparkdsg")
    mesh = Path(scannet_scene["path"]) / "scene_vh_clean_2.ply"
    (backend / "mesh.ply").symlink_to(mesh)
    task = {
        "scene": scannet_scene,
        "labelspace": {"object_labels": [5]},
        "semantics": {"type": "annotations"},
        "hydra": {"active_window": {"type": "ReconstructionModule"}},
    }
    (output / "task.json").write_text(json.dumps(task))
    (output / "visible_objects.json").write_text(json.dumps({"1": 3}))
    (output / "observed_objects.json").write_text(
        json.dumps({"1": [[10, 0, 1], [11, 1, 2]]})
    )
    return output


def test_saved_object_result_scores_observed_bounds_without_a_tracker(
    saved_scannet_result,
):
    result = evaluate_object_result(saved_scannet_result)
    assert result["objects"]["aabb"]["0.5"]["visible"]["f1"] == 1
    assert result["objects"]["annotation_geometry"]["observed_extent"]["0.5"]["f1"] == 1
    assert (
        json.loads((saved_scannet_result / "object_metrics.json").read_text()) == result
    )


def test_configured_association_gate_controls_detection_and_surface_scores(
    saved_scannet_result,
):
    import spark_dsg

    graph_path = saved_scannet_result / "backend/dsg.sparkdsg"
    graph = spark_dsg.SceneGraph.load(graph_path)
    attrs = graph.get_node(spark_dsg.NodeSymbol("O", 0)).attributes
    attrs.bounding_box = spark_dsg.BoundingBox(
        np.array([0.08, 1, 1]), np.array([10.04, 0.5, 1.5])
    )
    attrs.mesh_connections = [0]
    graph.save(graph_path)
    np.savez(saved_scannet_result / "object_surfaces.npz", **{"1": [[10, 0, 1]]})
    task_path = saved_scannet_result / "task.json"
    task = json.loads(task_path.read_text())
    task["evaluation"] = {"object_association": {"method": "iou", "threshold": 0.05}}
    task_path.write_text(json.dumps(task))

    loose = evaluate_object_result(saved_scannet_result)
    assert loose["objects"]["visible"]["f1"] == 1
    assert loose["objects"]["visible"]["mean_iou"] == pytest.approx(0.08, abs=1e-06)
    assert loose["objects"]["association"] == {"method": "iou", "threshold": 0.05}
    assert loose["objects"]["surfaces"]["matched_macro"]["0.05"] == {
        "precision": 1,
        "recall": 1,
    }

    task["evaluation"]["object_association"]["threshold"] = 0.1
    task_path.write_text(json.dumps(task))
    strict = evaluate_object_result(saved_scannet_result)
    assert strict["objects"]["visible"]["f1"] == 0
    assert strict["objects"]["visible"]["mean_iou"] is None
    assert strict["objects"]["surfaces"]["matched_macro"]["0.05"] == {
        "precision": None,
        "recall": None,
    }


def test_centroid_associations_drive_surfaces_even_with_poor_box_overlap(
    saved_scannet_result,
):
    import spark_dsg

    graph_path = saved_scannet_result / "backend/dsg.sparkdsg"
    graph = spark_dsg.SceneGraph.load(graph_path)
    attrs = graph.get_node(spark_dsg.NodeSymbol("O", 0)).attributes
    attrs.position = np.array([10.5, 0.5, 1.5])
    attrs.bounding_box = spark_dsg.BoundingBox(np.full(3, 0.01), attrs.position)
    attrs.mesh_connections = [0]
    graph.save(graph_path)
    np.savez(saved_scannet_result / "object_surfaces.npz", **{"1": [[10, 0, 1]]})
    task_path = saved_scannet_result / "task.json"
    task = json.loads(task_path.read_text())
    task["evaluation"] = {
        "object_association": {"method": "centroid", "threshold": 0.1}
    }
    task_path.write_text(json.dumps(task))
    report = evaluate_object_result(saved_scannet_result)["objects"]
    assert report["visible"]["f1"] == 1
    assert report["visible"]["mean_iou"] < 0.00001
    assert report["surfaces"]["scored_matches"] == 1
    assert report["surfaces"]["matched_macro"]["0.05"] == {"precision": 1, "recall": 1}
