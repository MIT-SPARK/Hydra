"""Semantic labels from dataset annotations or semantic_inference."""

import numpy as np

from hydra_python.datasets.readers.common import remap_labels


class YoloePredictor:
    def __init__(self, config):
        from semantic_inference.models import InstanceSegmenter

        prompts = config["model"]["text_prompt"]
        ids = config["label_ids"]
        if not prompts or len(prompts) != len(ids) or any(label <= 0 for label in ids):
            raise ValueError("Provide one positive label_id per YOLOE text prompt")

        self.labels = np.array([0, *ids], dtype=np.int32)
        self.model = InstanceSegmenter.construct(
            instance_model={**config["model"], "type": "yoloe"},
            use_instance_tracker=False,
        ).to(config.get("device", "cuda:0"))
        self.model.eval()

    def __call__(self, rgb):
        instances = self.model.segment(rgb).instances
        categories = np.asarray(instances, dtype=np.uint32) & 0xFFFF
        return self.labels[categories]


def semantic_labels(frame, config, predictor):
    labels = predictor(frame.rgb) if predictor is not None else frame.labels
    if labels is None:
        raise ValueError(f"{frame.source_id}: requested semantic labels unavailable")

    if config.get("mapping") is not None:
        labels = remap_labels(labels, config["mapping"])

    return labels
