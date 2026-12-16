"""Admission limits for optional GT workers; active graphs finish normally."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ResourceLimits:
    """Own the concurrency and extra-worker admission thresholds."""

    gt_workers: int = 6
    learned_workers: int = 2
    workers_per_gpu: int = 3
    minimum_gpu_free_mib: int = 3000
    minimum_ram_available_gib: int = 12
    maximum_load_average: float = 28.0
    minimum_disk_free_gib: int = 75
    minimum_primary_frames: int = 100


LIMITS = ResourceLimits()
