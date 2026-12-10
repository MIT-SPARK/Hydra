"""Object associations through the scene-graph API."""

import numpy as np
import spark_dsg
from hydra_python.evaluation.objects import score_objects


def test_graph_object_matching_rejects_duplicate_predictions():
    reference = spark_dsg.SceneGraph()
    prediction = spark_dsg.SceneGraph()
    for graph, ids in ((reference, [0]), (prediction, [1, 2])):
        for index in ids:
            attrs = spark_dsg.ObjectNodeAttributes()
            attrs.position = np.array([1.0, 2.0, 3.0])
            attrs.semantic_label = 3
            graph.add_node(
                spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", index), attrs
            )

    result = score_objects(reference, prediction, no_iou=True)
    assert len(result["matches"]) == 1
    assert result["precision"] == 0.5
    assert result["recall"] == 1
    assert result["distances"].tolist() == [0]
