"""Print the latest durable full-dataset generation progress."""

import json

from corpus import ROOT


def main():
    """Summarize scene status, current GPUs and artifact index."""
    progress = json.loads((ROOT / "progress.json").read_text())
    print("Updated:", progress["updated"], "Phase:", progress["phase"])
    for mode in ("annotations", "learned"):
        print(mode)
        for dataset in ("mp3d", "hm3d", "scannet", "3rscan"):
            rows = [
                row
                for row in progress["scene_counts"]
                if row["mode"] == mode and row["dataset"] == dataset
            ]
            counts = {row["status"]: row["scenes"] for row in rows}
            print(" ", dataset, counts)

    print("Validated graphs:", progress["validated_graphs"])
    print("Free GiB:", round(progress["free_bytes"] / 1024**3, 1))
    for running in progress["running"]:
        print(
            "GPU",
            running["gpu"],
            running["dataset"],
            running["scene_id"],
            running.get("progress", {}),
        )

    print("Graphs:", progress["graph_index"])


if __name__ == "__main__":
    main()
