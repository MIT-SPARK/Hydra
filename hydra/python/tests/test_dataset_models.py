"""Dataset inference preserves the public segmenter's RGB input contract."""

import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest
from hydra_python.datasets.models import YoloePredictor, predict_instances
from hydra_python.datasets.types import Frame


def test_pose_upright_restores_pixel_grid():
    class Predictor:
        def predict(self, rgb):
            np.testing.assert_array_equal(rgb[..., 0], [[2, 4, 6], [1, 3, 5]])
            return rgb[..., 0].astype(np.int32), rgb[..., 0].astype(np.int32) + 10

    pose = np.eye(4)
    pose[:3, :3] = [[0, 0, -1], [0, 1, 0], [1, 0, 0]]
    rgb = np.zeros((3, 2, 3), np.uint8)
    rgb[..., 0] = [[1, 2], [3, 4], [5, 6]]
    frame = Frame("0", 0, pose, rgb, np.ones((3, 2)))
    labels, instances = predict_instances(frame, Predictor(), upright=True)
    np.testing.assert_array_equal(labels, rgb[..., 0])
    np.testing.assert_array_equal(instances, rgb[..., 0] + 10)
    np.testing.assert_array_equal(frame.rgb, rgb)


def test_yoloe_rotated_overlap(monkeypatch):
    torch = pytest.importorskip("torch")
    module = pytest.importorskip("semantic_inference.models.instance_segmenter")

    class OverlappingDetections(torch.nn.Module):
        def forward(self, image):
            masks = torch.zeros((2, *image.shape[:2]), dtype=torch.bool)
            masks[:, 0, 0] = True
            return (
                torch.tensor([0, 1]),
                masks,
                torch.zeros((2, 4)),
                torch.tensor([0.9, 0.4]),
            )

    def construct(**options):
        options.pop("instance_model")
        config = module.InstanceSegmenterConfig(**options)
        config.instance_model = SimpleNamespace(create=OverlappingDetections)
        return module.InstanceSegmenter(config)

    monkeypatch.setattr(module.InstanceSegmenter, "construct", construct)
    predictor = YoloePredictor(
        {
            "model": {"text_prompt": ["chair", "pillow"]},
            "label_ids": [3, 8],
            "device": "cpu",
            "rotation_type": "ROTATE_90_CLOCKWISE",
            "mask_overlap_policy": "confidence",
        }
    )
    labels, instances = predictor.predict(np.zeros((2, 3, 3), dtype=np.uint8))

    np.testing.assert_array_equal(labels, [[0, 0, 0], [3, 0, 0]])
    np.testing.assert_array_equal(instances, [[0, 0, 0], [1, 0, 0]])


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
