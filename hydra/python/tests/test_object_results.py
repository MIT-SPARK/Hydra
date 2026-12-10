import json
from pathlib import Path

import hydra_python as hydra
import numpy as np
import pytest
from hydra_python.evaluation.object_results import (
    evaluate_object_result,
    object_metrics,
    observed_object_scores,
    scannet_reference,
)


def test_object_metrics_use_the_same_thresholds_for_all_and_visible_references():
    reference = [
        {"id": 1, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]},
        {"id": 2, "label": 4, "box": [[2, 0, 0], [3, 1, 1]]},
    ]
    predictions = [{"label": 3, "box": [[0, 0, 0], [1, 1, 0.4]]}]
    result = object_metrics(predictions, reference, {"1": 3, "2": 2})
    assert result["reference"]["all"] == 2
    assert result["reference"]["visible"] == 1
    assert result["objects_aabb"]["0.25"]["all"]["recall"] == 0.5
    assert result["objects_aabb"]["0.25"]["visible"]["recall"] == 1
    assert result["objects_aabb"]["0.5"]["all"]["matched"] == 0
    assert result["objects_aabb"]["0.5"]["visible"]["matched"] == 0


def test_observed_geometry_distinguishes_hidden_extent_from_reconstruction_loss():
    reference = [{"id": 1, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]}]
    observations = {"1": [[0, 0, 0], [1, 1, 0]]}
    predictions = [{"label": 3, "box": [[0, 0, 0], [1.05, 1.05, 0.05]]}]
    scores = observed_object_scores(predictions, reference, observations, 0.05)
    assert scores["full_extent"]["0.25"]["f1"] == 0
    assert scores["observed_extent"]["0.25"]["f1"] == 1


@pytest.fixture
def scannet_scene(tmp_path):
    root = tmp_path / "scene"
    root.mkdir()
    pytest.importorskip("plyfile")
    (root / "scene_vh_clean_2.ply").write_text(
        "ply\nformat ascii 1.0\nelement vertex 4\n"
        "property float x\nproperty float y\nproperty float z\n"
        "element face 1\nproperty list uchar int vertex_indices\nend_header\n"
        "10 0 1\n11 1 2\n12 2 3\n13 3 4\n3 0 1 2\n"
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
    assert objects[0]["id"] == 1
    assert objects[0]["label"] == 5
    np.testing.assert_array_equal(objects[0]["box"], [[10, 0, 1], [11, 1, 2]])


@pytest.mark.skipif(hydra.BINDINGS_ERROR is not None, reason="Hydra bindings required")
def test_saved_object_result_scores_observed_bounds_without_a_tracker(
    scannet_scene, tmp_path
):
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

    result = evaluate_object_result(output)
    assert result["objects_aabb"]["0.5"]["visible"]["f1"] == 1
    assert result["annotation_geometry"]["observed_extent"]["0.5"]["f1"] == 1
    assert json.loads((output / "object_metrics.json").read_text()) == result
