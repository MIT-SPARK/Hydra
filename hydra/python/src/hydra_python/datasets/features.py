"""SigLIP2 features for retained keyframes."""

from pathlib import Path

import numpy as np

from hydra_python.datasets.artifacts import validate_result, write_json


def encode_keyframes(result, model_path, output, device="cuda:0"):
    import torch
    from PIL import Image
    from transformers import AutoModel, AutoProcessor

    from hydra_python.image_store import FrameKind, ImageStore

    result = Path(result)
    model_path = Path(model_path)
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)

    metadata = validate_result(result)
    if output.resolve().is_relative_to(result.resolve()):
        raise ValueError("Write features outside the dataset result")

    model = (
        AutoModel.from_pretrained(model_path, local_files_only=True).to(device).eval()
    )
    processor = AutoProcessor.from_pretrained(model_path, local_files_only=True)
    vectors = []
    ids = []
    with ImageStore.open(result) as store:
        for frame in store.frames(kind=FrameKind.KEYFRAME):
            with Image.open(frame.rgb_path) as image:
                inputs = processor(images=image.convert("RGB"), return_tensors="pt").to(
                    device
                )

            with torch.inference_mode():
                vector = model.get_image_features(**inputs).float()
                vector = torch.nn.functional.normalize(vector, dim=-1)

            vectors.append(vector.cpu().numpy()[0])
            ids.append(frame.frame_id)

    if not vectors:
        raise ValueError("Result has no keyframes to encode")

    output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(
        output / "features.npz",
        frame_ids=np.asarray(ids, dtype=np.int64),
        features=np.stack(vectors),
    )
    write_json(
        output / "features.json",
        {
            "task_id": metadata["task_id"],
            "model": str(model_path.resolve()),
            "frames": len(ids),
        },
    )
