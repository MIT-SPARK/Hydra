"""Check GPU models, bindings, and multi-floor pilot source annotations."""

from pathlib import Path

import hydra_python as hydra
import torch

print("Hydra", hydra.__file__, "bindings", hydra.BINDINGS_ERROR, flush=True)
print("GPU", torch.cuda.is_available(), torch.cuda.get_device_name(0), flush=True)
from hydra_python.datasets.models import ImageEncoder

encoder = ImageEncoder(
    {
        "model_name": "/home/ubuntu/colcon_ws/profiling/mp3d/models/siglip2",
        "device": "cuda",
    }
)
print(
    "SigLIP query dimensions",
    len(encoder.queries(["bedroom"])["embeddings"][0]),
    flush=True,
)
for name in ["00843-DYehNKdT76V", "00862-LT9Jq6dN3Ea"]:
    root = Path("/mnt/mirrors/hm3d") / name
    print(name, [p.name for p in root.iterdir()], flush=True)
