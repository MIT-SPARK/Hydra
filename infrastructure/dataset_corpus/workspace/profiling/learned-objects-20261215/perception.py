"""Pose-based image orientation and controlled learned-mask experiments."""

import copy
import hashlib
import io
import json
import os
from pathlib import Path

import diagnostics
import imageio.v3 as iio
import numpy as np
import torch
from adapters import CachedEncoder, _key, study_reader
from hydra_python.datasets.models import YoloePredictor
from references import ROOT as SHARED_ROOT
from semantic_inference.models import InstanceSegmenter

ROOT = Path(__file__).resolve().parent
_frame = None
_native = None


class AtomicEncoder(CachedEncoder):
    def __call__(self, rgb):
        """Publish complete feature arrays when workers share uncached images."""
        self.frames += 1
        if self.frames % 100 == 0:
            print("FRAMES", self.frames, flush=True)

        path = (
            SHARED_ROOT / "cache" / (_key(self.config, rgb.tobytes()) + ".feature.npy")
        )
        if path.exists():
            return np.load(path)

        value = self._model()(rgb)
        temporary = path.with_suffix("." + str(os.getpid()) + ".npy")
        np.save(temporary, value)
        temporary.replace(path)
        return value


class PerceptionReader:
    def __init__(self, scene):
        self.reader = study_reader(scene)
        self.scene = self.reader.scene
        self.camera = self.reader.camera

    def __iter__(self):
        global _frame
        global _native
        for frame in self.reader:
            _frame = frame
            _native = iio.imread(
                io.BytesIO(self.reader.read(frame.source_id + ".color.jpg"))
            )
            yield frame

    def close(self):
        """Close the native recording reader."""
        self.reader.close()


class PerceptionPredictor:
    def __init__(self, config):
        self.config = config
        self.model = None

    def _predict_image(self, image, settings):
        public = settings.get("implementation") == "public"
        policy = settings.get("overlap", "legacy")
        if self.model is None:
            if public:
                self.model = YoloePredictor(
                    {
                        **self.config,
                        "mask_overlap_policy": "confidence"
                        if policy == "confidence"
                        else "detection_order",
                    }
                )
            else:
                self.model = InstanceSegmenter.construct(
                    instance_model={**self.config["model"], "type": "yoloe"},
                    use_instance_tracker=False,
                ).to("cuda")
                self.model.eval()

        if public:
            return self.model.predict(image)

        with torch.no_grad():
            categories, masks, boxes, confidence = self.model.segmenter(
                image[:, :, ::-1].copy()
            )

        labels = np.zeros(image.shape[:2], dtype=np.int32)
        instances = np.zeros_like(labels)
        if masks is None:
            return labels, instances

        masks = masks.cpu().numpy()
        categories = np.asarray(self.config["label_ids"])[categories.numpy()]
        confidence = confidence.numpy()
        order = np.arange(len(categories))
        if policy == "confidence":
            order = np.argsort(confidence, kind="stable")
        elif policy == "small":
            order = np.argsort(-masks.sum(axis=(1, 2)), kind="stable")

        for index in order:
            labels[masks[index]] = categories[index]
            instances[masks[index]] = index + 1

        return labels, instances

    def predict(self, rgb):
        """Infer without annotations and restore predictions to the fusion camera."""
        settings = self.config.get("preprocessing", {})
        up = _frame.world_T_body[:3, :3].T @ np.array([0, 0, 1])
        quarter = (
            (
                (1 if up[0] > 0 else 3)
                if abs(up[0]) > abs(up[1])
                else (0 if up[1] < 0 else 2)
            )
            if settings.get("upright")
            else 0
        )
        source = _native if settings.get("native_resolution") else rgb
        digest = hashlib.sha256(json.dumps(self.config, sort_keys=True).encode())
        digest.update(source.tobytes())
        digest.update(str(quarter).encode())
        cache = ROOT / "cache" / (digest.hexdigest() + ".npz")
        if cache.exists():
            with np.load(cache) as data:
                result = data["labels"], data["instances"]
                diagnostics._prediction = result
                return result

        image = np.ascontiguousarray(np.rot90(source, quarter))
        labels, instances = self._predict_image(image, settings)
        labels = np.rot90(labels, -quarter).copy()
        instances = np.rot90(instances, -quarter).copy()
        if settings.get("native_resolution"):
            labels = labels[::2, ::2].copy()
            instances = instances[::2, ::2].copy()

        if settings.get("verify_legacy_cache"):
            previous = copy.deepcopy(self.config)
            previous["preprocessing"].pop("implementation")
            previous["preprocessing"].pop("verify_legacy_cache")
            old_digest = hashlib.sha256(json.dumps(previous, sort_keys=True).encode())
            old_digest.update(source.tobytes())
            old_digest.update(str(quarter).encode())
            with np.load(ROOT / "cache" / (old_digest.hexdigest() + ".npz")) as prior:
                if not np.array_equal(labels, prior["labels"]) or not np.array_equal(
                    instances, prior["instances"]
                ):
                    raise RuntimeError(
                        "Public inference changed learned masks or instance identities"
                    )

        temporary = cache.with_suffix("." + str(os.getpid()) + ".npz")
        np.savez_compressed(temporary, labels=labels, instances=instances)
        temporary.replace(cache)
        result = labels, instances
        diagnostics._prediction = result
        return result
