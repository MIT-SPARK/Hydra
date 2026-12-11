import numpy as np
import pytest
import spark_dsg
from hydra_python.evaluation.object_surfaces import (
    object_surface_scores,
    point_surface_scores,
)
from hydra_python.evaluation.objects import Object, graph_objects, match_objects


def test_surface_scores_distinguish_outliers_from_missing_surface():
    reference = [[0, 0, 0], [1, 0, 0]]
    prediction = [[0.02, 0, 0], [0, 3, 0], [0, 4, 0]]
    result = point_surface_scores(prediction, reference)
    assert result["0.05"]["precision"] == 1 / 3
    assert result["0.05"]["recall"] == 1 / 2


def test_empty_shape_has_zero_coverage():
    result = point_surface_scores(np.empty((0, 3)), [[0, 0, 0]])
    assert result["0.05"] == {"precision": 0.0, "recall": 0.0}


def test_object_surface_evaluation_uses_world_geometry_and_counts_missed_objects():
    graph = spark_dsg.SceneGraph()
    attrs = spark_dsg.KhronosObjectAttributes()
    attrs.bounding_box = spark_dsg.BoundingBox(np.ones(3), np.array([-2.0, 1.0, 3.0]))
    attrs.semantic_label = 3
    attrs.mesh().resize_vertices(2)
    attrs.mesh().set_pos(0, [0.0, 0.0, 0.0])
    attrs.mesh().set_pos(1, [0.2, 0.0, 0.0])
    graph.add_node(spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", 1), attrs)
    reference = [
        Object.from_box(1, 3, [[-4.5, 0.5, 2.5], [0.5, 1.5, 3.5]]),
        Object.from_box(2, 4, [[9.0, 9.0, 9.0], [10.0, 10.0, 10.0]]),
    ]
    result = surface_report(
        graph,
        reference,
        {
            "1": np.array([[-2.0, 1.0, 3.0], [-1.8, 1.0, 3.0]]),
            "2": np.array([[9.5, 9.5, 9.5]]),
        },
    )
    assert result["per_object"][0]["predicted_points"] == 2
    assert result["per_object"][0]["iou"] == pytest.approx(0.2)
    assert result["per_object"][0]["scores"]["0.05"] == {
        "precision": 1.0,
        "recall": 1.0,
    }
    assert result["macro"]["0.05"] == {"precision": 0.5, "recall": 0.5}
    assert result["matched_macro"]["0.05"] == {"precision": 1.0, "recall": 1.0}
    assert result["matched_objects"] == 1
    assert result["scored_matches"] == 1


def test_missing_reference_geometry_remains_visible_in_the_report():
    result = surface_report(
        spark_dsg.SceneGraph(), [Object.from_box(7, 3, [[0, 0, 0], [1, 1, 1]])], {}
    )
    assert result["matched_macro"]["0.05"] == {"precision": None, "recall": None}
    assert result["missing_reference_geometry"] == [7]
    assert len(result["per_object"]) == 1
    assert result["macro"]["0.05"] == {"precision": 0.0, "recall": 0.0}


def test_hydra_surface_geometry_uses_scene_mesh_coordinates():
    graph = spark_dsg.SceneGraph()
    mesh = spark_dsg.Mesh()
    mesh.resize_vertices(2)
    mesh.set_pos(0, [-2.0, 1.0, 3.0])
    mesh.set_pos(1, [-1.8, 1.0, 3.0])
    graph.mesh = mesh
    attrs = spark_dsg.ObjectNodeAttributes()
    attrs.bounding_box = spark_dsg.BoundingBox(np.ones(3), np.array([-2.0, 1.0, 3.0]))
    attrs.semantic_label = 3
    attrs.mesh_connections = [0, 1]
    graph.add_node(spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", 1), attrs)
    result = surface_report(
        graph,
        [Object.from_box(1, 3, [[-2.5, 0.5, 2.5], [-1.5, 1.5, 3.5]])],
        {"1": np.array([[-2.0, 1.0, 3.0], [-1.8, 1.0, 3.0]])},
    )
    assert result["per_object"][0]["predicted_points"] == 2
    assert result["macro"]["0.05"] == {"precision": 1.0, "recall": 1.0}


def surface_report(graph, reference, surfaces):
    predictions = graph_objects(graph)
    matches = match_objects(predictions, reference)
    return object_surface_scores(graph, predictions, reference, surfaces, matches)
