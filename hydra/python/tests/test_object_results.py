import json

import numpy as np
import pytest
from hydra_python.evaluation.object_results import (
    observed_object_scores,
    scannet_reference,
)
from hydra_python.evaluation.objects import object_box_diagnostics


def test_box_diagnostics_distinguish_category_errors_from_missing_extent():
    reference = [{"id": 7, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]}]
    predictions = [
        {"id": 10, "label": 3, "box": [[0, 0, 0], [1, 1, 0.1]]},
        {"id": 11, "label": 4, "box": [[0, 0, 0], [1, 1, 1]]},
    ]
    result = object_box_diagnostics(predictions, reference)[0]
    assert result["reference_id"] == 7
    assert result["prediction_id"] == 10
    assert result["best_same_category_iou"] == pytest.approx(0.1)
    assert result["best_any_category_iou"] == 1
    assert result["extent_ratio"] == [1, 1, 0.1]

    missing = object_box_diagnostics([], reference)[0]
    assert missing["prediction_id"] is None
    assert missing["extent_ratio"] is None
    assert missing["best_same_category_iou"] == 0


def test_observed_geometry_distinguishes_hidden_extent_from_reconstruction_loss():
    reference = [{"id": 1, "label": 3, "box": [[0, 0, 0], [1, 1, 1]]}]
    observations = {"1": [[0, 0, 0], [1, 1, 0]]}
    predictions = [{"label": 3, "box": [[0, 0, 0], [1.05, 1.05, 0.05]]}]
    scores = observed_object_scores(predictions, reference, observations, 0.05)
    assert scores["full_extent"]["0.25"]["f1"] == 0
    assert scores["observed_extent"]["0.25"]["f1"] == 1


def test_scannet_reference_uses_instance_ids_categories_and_native_mesh_frame(tmp_path):
    root = tmp_path / "scene"
    root.mkdir()
    pytest.importorskip("plyfile")
    (root / "scene_vh_clean_2.ply").write_text(
        "ply\nformat ascii 1.0\nelement vertex 4\n"
        "property float x\nproperty float y\nproperty float z\nend_header\n"
        "10 0 1\n11 1 2\n12 2 3\n13 3 4\n"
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
    objects = scannet_reference(
        {
            "path": str(root),
            "scene_id": "scene",
            "options": {"category_file": str(categories)},
        },
        [5],
    )
    assert len(objects) == 1
    assert objects[0]["id"] == 1
    assert objects[0]["label"] == 5
    np.testing.assert_array_equal(objects[0]["box"], [[10, 0, 1], [11, 1, 2]])
