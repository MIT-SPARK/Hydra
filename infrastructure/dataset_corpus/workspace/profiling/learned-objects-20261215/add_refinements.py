"""Separate geometric fragmentation from semantic naming and false positives."""

import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "graph-tuning-20261214"))
from hydra_python.datasets.tasks import task_id
from references import ALIASES


def _expand_vocabulary(task):
    mapping = {row["name"]: row["label"] for row in task["labelspace"]["label_names"]}
    allowed = set(task["labelspace"]["object_labels"])
    pairs = list(
        zip(task["semantics"]["model"]["text_prompt"], task["semantics"]["label_ids"])
    )
    names = {name for name, label in pairs}
    for name, category in ALIASES.items():
        if name not in names and mapping.get(category) in allowed:
            pairs.append((name, mapping[category]))

    for name in ("book", "bottle", "vase", "box", "bag"):
        if name not in names:
            pairs.append((name, mapping["objects"]))

    task["semantics"]["model"]["text_prompt"] = [name for name, label in pairs]
    task["semantics"]["label_ids"] = [label for name, label in pairs]


def main():
    """Append focused comparisons without altering any existing task."""
    manifest = ROOT / "tasks.jsonl"
    tasks = [json.loads(line) for line in manifest.read_text().splitlines()]
    original = next(
        task for task in tasks if task["provenance"]["variant"] == "upright-confidence"
    )
    for name, observations in (
        ("confirmed-5", 5),
        ("confirmed-3", 3),
        ("merged-geometry", 3),
        ("no-visibility", 3),
        ("padded-bounds", 3),
        ("aliases-3", 3),
        ("aliases-5", 5),
        ("aliases-merged", 3),
        ("aliases-low-5", 5),
        ("aliases-lower-5", 5),
    ):
        if any(task["provenance"]["variant"] == name for task in tasks):
            continue

        task = copy.deepcopy(original)
        active = task["hydra"]["active_window"]
        active["tracker"]["min_num_observations"] = observations
        if "merged" in name:
            active["tracker"].update(
                merge_tracks=True, voxel_size=0.1, merge_containment_threshold=0.2
            )
            task["hydra"]["backend"]["update_functors"]["objects"]["enable_merging"] = (
                False
            )

        if name == "no-visibility":
            active["object_extractor"]["geometry"]["projective_consistency"] = False

        if name == "padded-bounds":
            active["object_extractor"].update(
                extent_padding=2.0, extent_trim_fraction=0
            )

        if name.startswith("aliases"):
            _expand_vocabulary(task)

        if name == "aliases-low-5":
            task["semantics"]["model"]["confidence_threshold"] = 0.15
        elif name == "aliases-lower-5":
            task["semantics"]["model"]["confidence_threshold"] = 0.1

        active["track_logger"]["log_path"] = str(ROOT / "tracks" / name)
        task["provenance"]["variant"] = name
        task["task_id"] = task_id(task)
        tasks.append(task)

    manifest.write_text("".join(json.dumps(task) + "\n" for task in tasks))
    print("TOTAL_TASKS", len(tasks), flush=True)


if __name__ == "__main__":
    main()
