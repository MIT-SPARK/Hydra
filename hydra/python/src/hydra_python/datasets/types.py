"""Small, scheduler-independent dataset contracts. Poses map optical camera to world."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class SceneSpec:
    dataset: str
    path: str
    scene_id: str
    options: dict = field(default_factory=dict)

    @property
    def root(self):
        return Path(self.path)


@dataclass
class Frame:
    source_id: str
    timestamp_ns: int
    world_T_body: np.ndarray
    rgb: np.ndarray
    depth: np.ndarray
    labels: np.ndarray | None = None
    # Zero is background; instance IDs must fit the native signed 16-bit image.
    instances: np.ndarray | None = None
    feature: np.ndarray | None = None
