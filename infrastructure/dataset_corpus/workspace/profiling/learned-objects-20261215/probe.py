"""Compare learned-mask evidence at native resolution and concrete vocabularies."""

import io
import json
import sys
from collections import Counter
from pathlib import Path

import imageio.v3 as iio
import numpy as np
import torch

ROOT = Path(__file__).resolve().parent
PILOT = ROOT.parent / "graph-tuning-20261214"
sys.path.insert(0, str(PILOT))

from adapters import study_reader
from evaluate import _objects
from hydra_python.datasets.types import SceneSpec
from semantic_inference.models import InstanceSegmenter


def _vocabulary(task, concrete):
    names = task["semantics"]["model"]["text_prompt"]
    ids = task["semantics"]["label_ids"]
    if not concrete:
        return names, ids

    replacements = {
        "cushion": "pillow",
        "lighting": "lamp",
        "tv monitor": "television",
        "chest of drawers": "dresser",
        "shelving": "bookshelf",
        "clothes": "clothing",
        "objects": "small object",
        "board panel": "whiteboard",
        "seating": "seat",
    }
    labels = set(task["labelspace"]["object_labels"])
    pairs = [
        (replacements.get(name, name), label)
        for name, label in zip(names, ids)
        if label in labels
    ]
    return [row[0] for row in pairs], [row[1] for row in pairs]


def _compose(masks, categories, confidence, ids, policy, allowed):
    labels = np.asarray(ids)[categories]
    order = np.arange(len(labels))
    if policy == "confidence":
        order = np.argsort(confidence, kind="stable")
    elif policy == "small":
        order = np.argsort(-masks.sum(axis=(1, 2)), kind="stable")

    packed = np.zeros(masks.shape[1:], dtype=np.int32)
    semantic = np.zeros_like(packed)
    for index in order:
        if policy != "legacy" and labels[index] not in allowed:
            continue

        packed[masks[index]] = index + 1
        semantic[masks[index]] = labels[index]

    return semantic, packed


def _evidence(frame, labels, instances, references):
    result = {}
    valid = np.isfinite(frame.depth) & (frame.depth > 0.1) & (frame.depth < 5.0)
    ids, sizes = np.unique(frame.instances[valid], return_counts=True)
    for target, size in zip(ids, sizes):
        if target not in references or size < 100:
            continue

        mask = (frame.instances == target) & valid
        prediction_ids, intersections = np.unique(instances[mask], return_counts=True)
        any_evidence = False
        correct_evidence = False
        best_iou = 0.0
        for prediction, intersection in zip(prediction_ids, intersections):
            if prediction == 0:
                continue

            any_evidence |= intersection >= size * 0.25
            correct = labels[mask & (instances == prediction)][0] == references[target]
            correct_evidence |= correct and intersection >= size * 0.25
            if correct:
                union = (
                    size
                    + np.count_nonzero((instances == prediction) & valid)
                    - intersection
                )
                best_iou = max(best_iou, float(intersection / union))

        result[int(target)] = {
            "any": int(any_evidence),
            "correct": int(correct_evidence),
            "iou25": int(best_iou >= 0.25),
        }

    return result


def main():
    """Run a fixed temporal sample with no annotation input to learned inference."""
    task = json.loads((ROOT / "tasks.jsonl").read_text().splitlines()[0])
    references = {obj.id: obj.label for obj in _objects(task)}
    reader = study_reader(SceneSpec(**task["scene"]))
    samples = set(np.linspace(0, 442, 25).astype(int).tolist())
    frames = []
    for index, frame in enumerate(reader):
        if index in samples:
            full = iio.imread(io.BytesIO(reader.read(frame.source_id + ".color.jpg")))
            frames.append((frame, full))

    reader.close()
    model = None
    output = []
    for concrete in (False, True):
        names, ids = _vocabulary(task, concrete)
        model = InstanceSegmenter.construct(
            instance_model={
                **task["semantics"]["model"],
                "type": "yoloe",
                "text_prompt": names,
            },
            use_instance_tracker=False,
        ).to("cuda")
        model.eval()
        variants = (
            [(0.5, 0), (1.0, 0)]
            if not concrete
            else [(1.0, 0), (1.0, 1), (1.0, 2), (1.0, 3)]
        )
        for scale, rotation in variants:
            counts = {policy: {} for policy in ("legacy", "confidence", "small")}
            for frame, full in frames:
                rgb = frame.rgb if scale == 0.5 else full
                rotated = np.ascontiguousarray(np.rot90(rgb, rotation))
                with torch.no_grad():
                    categories, masks, boxes, confidence = model.segmenter(
                        rotated[:, :, ::-1].copy()
                    )

                if masks is None:
                    categories = np.empty(0, dtype=int)
                    masks = np.empty((0, *rotated.shape[:2]), dtype=bool)
                    confidence = np.empty(0)
                else:
                    categories = categories.numpy()
                    masks = masks.cpu().numpy()
                    confidence = confidence.numpy()

                masks = np.rot90(masks, -rotation, axes=(1, 2)).copy()
                for policy in counts:
                    labels, instances = _compose(
                        masks,
                        categories,
                        confidence,
                        ids,
                        policy,
                        task["labelspace"]["object_labels"],
                    )
                    if scale == 1.0:
                        labels = labels[::2, ::2]
                        instances = instances[::2, ::2]

                    evidence = _evidence(frame, labels, instances, references)
                    for target, values in evidence.items():
                        counts[policy].setdefault(target, Counter()).update(values)

            for policy, evidence in counts.items():
                row = {
                    "concrete_vocabulary": concrete,
                    "scale": scale,
                    "rotation_ccw": rotation * 90,
                    "policy": policy,
                    "objects": evidence,
                    "any_objects": sum(value["any"] > 0 for value in evidence.values()),
                    "correct_objects": sum(
                        value["correct"] > 0 for value in evidence.values()
                    ),
                    "iou25_objects": sum(
                        value["iou25"] > 0 for value in evidence.values()
                    ),
                }
                output.append(row)
                print(
                    "PROBE",
                    {key: value for key, value in row.items() if key != "objects"},
                    flush=True,
                )

            (ROOT / "perception_probe.json").write_text(json.dumps(output, indent=2))

        del model
        torch.cuda.empty_cache()


if __name__ == "__main__":
    main()
