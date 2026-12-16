"""Inventory local dataset inputs and annotation availability without loading meshes."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DATASETS = {
    "mp3d": Path("/mnt/mirrors/mp3d"),
    "hm3d": Path("/mnt/mirrors/hm3d"),
    "scannet": Path("/mnt/mirrors/ScanNet/scans"),
    "3rscan": Path("/mnt/mirrors/3RSCAN"),
}


def main():
    """Record every discovered scene and explicit missing-input reasons."""
    rows = []
    for dataset, root in DATASETS.items():
        for scene in sorted(path for path in root.iterdir() if path.is_dir()):
            files = {path.name for path in scene.iterdir()}
            if dataset in ("mp3d", "hm3d"):
                meshes = sorted(
                    name
                    for name in files
                    if name.endswith(".glb") and ".semantic." not in name
                )
                basis = [name for name in meshes if name.endswith(".basis.glb")]
                meshes = basis or meshes
                if not meshes:
                    continue

                missing = [] if len(meshes) == 1 else ["ambiguous RGB meshes"]
                if dataset == "mp3d":
                    needed = [scene.name + ".house", scene.name + "_semantic.ply"]
                else:
                    stem = meshes[0].removesuffix(".basis.glb").removesuffix(".glb")
                    needed = [stem + ".semantic.glb", stem + ".semantic.txt"]

                missing += [name for name in needed if name not in files]
                ready = len(meshes) == 1
                mesh = str(scene / meshes[0])
            elif dataset == "scannet":
                sensors = [name for name in files if name.endswith(".sens")]
                if not sensors:
                    continue

                ready = len(sensors) == 1
                needed = [
                    scene.name + "_2d-label-filt.zip",
                    scene.name + "_2d-instance-filt.zip",
                ]
                missing = [name for name in needed if name not in files]
                mesh = None
            else:
                if "sequence.zip" not in files and "sequence" not in files:
                    continue

                ready = True
                needed = [
                    "labels.instances.annotated.v2.ply",
                    "mesh.refined.0.010000.segs.v2.json",
                    "semseg.v2.json",
                ]
                missing = [name for name in needed if name not in files]
                mesh = None

            rows.append(
                {
                    "dataset": dataset,
                    "scene_id": scene.name,
                    "path": str(scene),
                    "mesh": mesh,
                    "rgbd_ready": ready,
                    "gt_ready": ready and not missing,
                    "missing_annotations": missing,
                }
            )

        subset = [row for row in rows if row["dataset"] == dataset]
        print(
            dataset,
            "scenes",
            len(subset),
            "GT",
            sum(row["gt_ready"] for row in subset),
            "RGBD",
            sum(row["rgbd_ready"] for row in subset),
            flush=True,
        )

    test_root = Path("/mnt/mirrors/ScanNet/scans_test")
    for sensor in sorted(test_root.glob("*/*.sens")):
        scene = sensor.parent
        rows.append(
            {
                "dataset": "scannet",
                "scene_id": scene.name,
                "path": str(scene),
                "mesh": None,
                "rgbd_ready": True,
                "gt_ready": False,
                "missing_annotations": ["ScanNet test annotations are unavailable"],
                "split": "test",
            }
        )

    output = {
        "scenes": rows,
        "definition": "Annotation eligibility checks required files; per-scene workers validate contents. Rescans and ScanNet recording variants retain their separate scene identities.",
    }
    (ROOT / "inventory.json").write_text(json.dumps(output, indent=2) + "\n")


if __name__ == "__main__":
    main()
