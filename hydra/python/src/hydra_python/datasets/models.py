"""Semantic labels from dataset annotations or semantic_inference."""

import numpy as np

from hydra_python.datasets.readers.common import remap_labels


def predict_instances(frame, predictor, *, upright=False):
    """Infer upright from a Z-up pose and restore masks to the fusion camera grid."""
    quarter = 0
    if upright:
        up = frame.world_T_body[:3, :3].T @ np.array([0, 0, 1])
        quarter = (
            (1 if up[0] > 0 else 3)
            if abs(up[0]) > abs(up[1])
            else (0 if up[1] < 0 else 2)
        )

    rgb = np.ascontiguousarray(np.rot90(frame.rgb, quarter))
    labels, instances = predictor.predict(rgb)
    return np.rot90(labels, -quarter).copy(), np.rot90(instances, -quarter).copy()


class YoloePredictor:
    def __init__(self, config):
        from semantic_inference.models import InstanceSegmenter

        prompts = config["model"]["text_prompt"]
        ids = config["label_ids"]
        if not prompts or len(prompts) != len(ids) or any(label <= 0 for label in ids):
            raise ValueError("Provide one positive label_id per YOLOE text prompt")

        self.labels = np.array([0, *ids], dtype=np.int32)
        instance_options = {
            name: config[name]
            for name in ("rotation_type", "mask_overlap_policy")
            if name in config
        }
        self.model = InstanceSegmenter.construct(
            instance_model={**config["model"], "type": "yoloe"},
            use_instance_tracker=False,
            **instance_options,
        ).to(config.get("device", "cuda"))
        self.model.eval()

    def predict(self, rgb):
        instances = np.asarray(self.model.segment(rgb).instances, dtype=np.uint32)
        # Packed predictions carry category in the low bits and instance in the high.
        categories = instances & 0xFFFF
        ids = instances >> 16
        return self.labels[categories], ids.astype(np.int32)

    def __call__(self, rgb):
        return self.predict(rgb)[0]


class ImageEncoder:
    """Use one model for image features and the corresponding region queries."""

    def __init__(self, config):
        from semantic_inference.models import SiglipEncoder

        self.prompt_template = config.get("prompt_template", "{name}")
        self.model = SiglipEncoder(config["model_name"]).to(
            config.get("device", "cuda")
        )

    def __call__(self, rgb):
        return self.model.embed_image([rgb])[0].cpu().numpy()

    def queries(self, prompts):
        text = [self.prompt_template.format(name=name) for name in prompts]
        return {
            "type": "from_config",
            "names": prompts,
            "embeddings": self.model.embed_text(text).cpu().numpy().tolist(),
        }


def semantic_labels(frame, config, predictor):
    labels = predictor(frame.rgb) if predictor is not None else frame.labels
    if labels is None:
        raise ValueError(f"{frame.source_id}: requested semantic labels unavailable")

    if config.get("mapping") is not None:
        labels = remap_labels(labels, config["mapping"])

    return labels
