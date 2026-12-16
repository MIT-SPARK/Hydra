"""Record the exact existing model artifacts used throughout corpus generation."""

import json
from pathlib import Path

import yaml
from corpus import ROOT, atomic_json, digest, now


def main():
    """Pin checkpoint and tokenizer contents without modifying the model cache."""
    profile = yaml.safe_load((ROOT / "profiles/mp3d-learned.yaml").read_text())
    directory = Path(profile["embeddings"]["model_name"])
    paths = [path for path in directory.iterdir() if path.is_file()]
    paths.extend(
        [
            Path(profile["semantics"][0]["model"]["model_name"]),
            Path("/home/ubuntu/.semantic_inference/mobileclip2_b.ts"),
        ]
    )
    files = {}
    for path in paths:
        stat = path.stat()
        files[str(path)] = {
            "sha256": digest(path),
            "size": stat.st_size,
            "mtime_ns": stat.st_mtime_ns,
        }

    metadata = json.loads((ROOT / "metadata.json").read_text())
    if "model_files" in metadata:
        assert metadata["model_files"] == files
    else:
        metadata.update(model_files=files, models_pinned_at=now())
        atomic_json(ROOT / "metadata.json", metadata)

    print("PINNED", len(files), "model/tokenizer files")


if __name__ == "__main__":
    main()
