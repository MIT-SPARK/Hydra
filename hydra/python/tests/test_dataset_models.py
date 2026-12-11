"""Dataset inference preserves the public segmenter's RGB input contract."""

import sys
from types import ModuleType, SimpleNamespace

import numpy as np
from hydra_python.datasets.models import YoloePredictor


def test_yoloe_predictions_preserve_rgb_colors_and_instance_ids(monkeypatch):
    class RGBSegmenter:
        @classmethod
        def construct(cls, **_config):
            return cls()

        def to(self, _device):
            return self

        def eval(self):
            pass

        def segment(self, rgb):
            red = rgb[..., 0] > rgb[..., 2]
            instances = np.where(red, (7 << 16) | 1, 0).astype(np.uint32)
            return SimpleNamespace(instances=instances)

    models = ModuleType("semantic_inference.models")
    models.InstanceSegmenter = RGBSegmenter
    monkeypatch.setitem(
        sys.modules, "semantic_inference", ModuleType("semantic_inference")
    )
    monkeypatch.setitem(sys.modules, "semantic_inference.models", models)
    predictor = YoloePredictor({"model": {"text_prompt": ["chair"]}, "label_ids": [3]})
    rgb = np.array([[[255, 0, 0], [0, 0, 255]]], dtype=np.uint8)
    labels, instances = predictor.predict(rgb)
    np.testing.assert_array_equal(labels, [[3, 0]])
    np.testing.assert_array_equal(instances, [[7, 0]])
