"""Object detection-stage observations alongside the native graph evaluation."""

import json
from collections import Counter

import numpy as np
from adapters import CachedPredictor
from hydra_python.evaluation.observations import Observations

_prediction = None
_task = None
_labels = {}


class DiagnosticPredictor(CachedPredictor):
    def predict(self, rgb):
        """Retain the masks actually passed to the pipeline for this frame."""
        global _prediction
        _prediction = super().predict(rgb)
        return _prediction


class DiagnosticObservations(Observations):
    def __init__(self, camera, config):
        super().__init__(camera, config)
        self.stages = {}
        self.frames = 0

    def add(self, frame):
        """Record target visibility and mask evidence using native reference labels."""
        super().add(frame)
        if _prediction is None:
            return

        labels, instances = _prediction
        detector = _task["hydra"]["active_window"]["object_detector"]
        ranges = frame.depth * self.ray_norm
        valid = (
            np.isfinite(ranges)
            & (ranges >= detector["min_range"])
            & (ranges <= detector["max_range"])
        )
        allowed = ~np.isin(labels, detector["instance_filter"]["invalid"])
        prediction_ids, counts = np.unique(
            instances[valid & allowed], return_counts=True
        )
        retained = prediction_ids[counts >= detector["min_cluster_size"]]
        retained = retained[retained != 0]
        filtered = np.isin(instances, retained) & valid & allowed
        ids, counts = np.unique(frame.instances[valid], return_counts=True)
        for instance, pixels in zip(ids, counts):
            if instance == 0 or pixels < 100:
                continue

            target = (frame.instances == instance) & valid
            category = _labels.get(int(instance))
            if category is None:
                continue

            row = self.stages.setdefault(int(instance), Counter(label=category))
            row["visible_frames"] += 1
            predicted, overlaps = np.unique(instances[target], return_counts=True)
            matched = predicted[(predicted != 0) & (overlaps >= pixels * 0.25)]
            row["mask_any_category_frames"] += int(len(matched) > 0)
            same = [
                value
                for value in matched
                if np.count_nonzero(
                    target & (instances == value) & (labels == category)
                )
                >= pixels * 0.25
            ]
            row["mask_same_category_frames"] += int(len(same) > 0)
            row["filter_surviving_frames"] += int(
                any(
                    np.count_nonzero(
                        target & filtered & (instances == value) & (labels == category)
                    )
                    >= pixels * 0.25
                    for value in same
                )
            )

        self.frames += 1

    def save(self, directory):
        """Save detection evidence alongside native annotation observations."""
        super().save(directory)
        (directory / "detection_stages.json").write_text(
            json.dumps(
                {
                    "frames": self.frames,
                    "taxonomy_source": "Native per-object reference labels",
                    "definition": "Per-target evidence: a predicted instance covers >=25% of valid annotated target pixels; targets have >=100 pixels. These are diagnostic coverage counts, not one-to-one 2D AP.",
                    "filter_scope": "Depth range, category allowlist and per-instance point count only. Native clustering and track/extraction losses are not separately instrumented.",
                    "objects": self.stages,
                },
                indent=2,
            )
        )


def configure(task):
    """Bind the diagnostic to the single task owned by this worker process."""
    global _task
    global _labels
    from evaluate import _objects

    _task = task
    _labels = {obj.id: obj.label for obj in _objects(task)}
