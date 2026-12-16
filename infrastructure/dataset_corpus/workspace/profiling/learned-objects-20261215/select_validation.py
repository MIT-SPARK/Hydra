"""Choose independent reference scans before measuring the improved settings."""

import hashlib
import json
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DATA = Path("/mnt/mirrors/3RSCAN")


def main():
    """Select one living space and one furnished workspace from unseen groups."""
    task = json.loads((ROOT / "tasks.jsonl").read_text().splitlines()[0])
    mapping = task["scene"]["options"]["category_mapping"]
    allowed = set(task["labelspace"]["object_labels"])
    inventory = {
        row["scene"]: row
        for row in json.loads(
            (ROOT.parent / "graph-tuning-20261214/recording_inventory.json").read_text()
        )
        if row["dataset"] == "3rscan"
    }
    used = {
        "00d42bed-778d-2ac6-86a7-0e0e5f5f5660",
        "5630cfd8-12bf-2860-8773-e3dde9da2aff",
    }
    candidates = []
    for group in json.loads((DATA / "3RScan.json").read_text()):
        members = {group["reference"], *(scan["reference"] for scan in group["scans"])}
        if members & used:
            continue

        name = group["reference"]
        annotation = DATA / name / "semseg.v2.json"
        if name not in inventory or not annotation.exists():
            continue

        count = inventory[name]["frames"]
        if not 250 <= count <= 1200:
            continue

        labels = Counter(
            mapping.get(row["label"].split(" /")[0], 0)
            for row in json.loads(annotation.read_text())["segGroups"]
        )
        objects = sum(value for label, value in labels.items() if label in allowed)
        classes = sum(label in allowed for label in labels)
        if not 12 <= objects <= 45 or classes < 6:
            continue

        candidates.append(
            {
                "scene": name,
                "frames": count,
                "objects": objects,
                "class_count": classes,
                "labels": dict(labels),
                "official_split": group["type"],
            }
        )

    candidates.sort(
        key=lambda row: hashlib.sha256(("20261215" + row["scene"]).encode()).hexdigest()
    )
    living = next(
        row
        for row in candidates
        if row["labels"].get(10, 0) > 0 and row["labels"].get(3, 0) >= 2
    )
    workspace = next(
        row
        for row in candidates
        if row["scene"] != living["scene"]
        and row["labels"].get(3, 0) >= 2
        and row["labels"].get(5, 0) >= 2
        and row["labels"].get(7, 0) > 0
    )
    selection = {
        "selection": "Disjoint reference/rescan groups; deterministic hash order; annotation category diversity and trajectory length only; no model scores used",
        "scenes": [
            {**living, "role": "living-space"},
            {**workspace, "role": "furnished-workspace"},
        ],
    }
    path = ROOT / "validation_selection.json"
    if path.exists() and json.loads(path.read_text()) != selection:
        raise RuntimeError("Would change the frozen validation selection")

    path.write_text(json.dumps(selection, indent=2))
    print(json.dumps(selection, indent=2), flush=True)


if __name__ == "__main__":
    main()
