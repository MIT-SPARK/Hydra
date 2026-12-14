"""Native place footprints and projected room overlap metrics."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


@dataclass
class Region:
    """A projected region in Hydra's Z-up world, with its vertical extent."""

    id: int
    category: str | None
    floor: int | None
    points: np.ndarray
    lower: float
    upper: float
    floor_bounds: tuple[float, float] | None = None

    def __post_init__(self):
        self.points = np.asarray(self.points, dtype=float).reshape(-1, 2)
        if not np.isfinite(self.points).all():
            raise ValueError("Region points must be finite")

        if not np.isfinite([self.lower, self.upper]).all() or self.lower > self.upper:
            raise ValueError("Region heights must be finite and ordered")

        if self.floor_bounds is not None:
            lower, upper = self.floor_bounds
            if not np.isfinite([lower, upper]).all() or lower > upper:
                raise ValueError("Floor bounds must be finite and ordered")


def _overlap(base, query, tree):
    if not len(base) or not len(query):
        return 0.0

    distances, _ = tree.query(base, distance_upper_bound=0.05)
    return min(float(np.isfinite(distances).sum()) / len(query), 1.0)


def downsample(points, resolution=0.05):
    """Average points in cloud-relative voxels, following Open3D's grid origin."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if not np.isfinite(points).all():
        raise ValueError("Region points must be finite")

    if not len(points):
        return points

    origin = points.min(axis=0) - resolution / 2
    cells = np.floor((points - origin) / resolution).astype(np.int64)
    _, groups, counts = np.unique(
        cells, axis=0, return_inverse=True, return_counts=True
    )
    sums = np.zeros((len(counts), 2))
    np.add.at(sums, groups, points)
    return sums / counts[:, None]


def plane_grid(lower, upper, resolution):
    """Return cell centers on a fixed world grid within the supplied bounds."""
    first = np.floor(np.asarray(lower) / resolution).astype(int)
    last = np.ceil(np.asarray(upper) / resolution).astype(int)
    grid = np.stack(
        np.meshgrid(
            np.arange(first[0], last[0]),
            np.arange(first[1], last[1]),
            indexing="ij",
        ),
        axis=-1,
    ).reshape(-1, 2)
    return (grid + 0.5) * resolution


def place_footprint(attrs, resolution=0.05):
    """Sample a GVD disk or native traversability radial boundary."""
    center = np.asarray(attrs.position)[:2]
    traversability = hasattr(attrs, "radii")
    radius = float(attrs.max_radius if traversability else attrs.distance)
    if not np.isfinite(radius) or radius < 0:
        raise ValueError("Place radius must be finite and nonnegative")

    points = plane_grid(center - radius, center + radius, resolution)
    local = points - center
    distance = np.linalg.norm(local, axis=1)
    if not traversability:
        return points[distance <= radius]

    radii = np.asarray(attrs.radii)
    if not len(radii) or not np.isfinite(radii).all() or np.any(radii < 0):
        raise ValueError(
            "Traversability radii must be nonempty, finite and nonnegative"
        )

    bins = np.mod(np.arctan2(local[:, 1], local[:, 0]) / (2 * np.pi), 1) * len(radii)
    left = np.floor(bins).astype(int)
    limit = radii[left] + (radii[(left + 1) % len(radii)] - radii[left]) * (bins - left)
    inside = (distance < attrs.min_radius) | (
        (distance <= radius) & (distance <= limit)
    )
    return points[inside]


def region_overlaps(reference, predicted):
    """Return GT-by-prediction directional overlaps using HOV-SG's 5 cm radius."""
    recall = np.zeros((len(reference), len(predicted)))
    precision = np.zeros_like(recall)
    gt_points = [downsample(room.points) for room in reference]
    pred_points = [downsample(room.points) for room in predicted]
    for i, (room, points) in enumerate(zip(reference, gt_points)):
        tree = cKDTree(points)
        for j, (prediction, candidates) in enumerate(zip(predicted, pred_points)):
            if room.floor != prediction.floor:
                continue

            recall[i, j] = _overlap(candidates, points, tree)
            precision[i, j] = _overlap(points, candidates, cKDTree(candidates))

    return recall, precision, [len(p) for p in gt_points], [len(p) for p in pred_points]


def overlap_scores(reference, predicted):
    """Score independent best room matches, retaining weighted reductions separately."""
    from hydra_python.evaluation.native import score_room_overlaps

    if not reference:
        raise ValueError("Region evaluation requires nonempty reference rooms")

    recall, precision, gt_sizes, pred_sizes = region_overlaps(reference, predicted)
    matched = score_room_overlaps(gt_sizes, pred_sizes, recall, precision)
    p = float(np.mean(matched.precisions)) if matched.precisions else 0.0
    r = float(np.mean(matched.recalls))
    return {
        "precision": p,
        "recall": r,
        "f1": 2 * p * r / (p + r) if p + r else 0.0,
        "area_weighted_precision": matched.total_precision,
        "area_weighted_recall": matched.total_recall,
        "reference_regions": len(reference),
        "predicted_regions": len(predicted),
    }, {"recall": recall, "precision": precision}
