"""Region segmentation metrics on observed HM3D ground truth."""

import numpy as np
from scipy.spatial import cKDTree


def downsample(points):
    # Open3D/HOV-SG use a grid origin half a voxel below each cloud's minimum.
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(points):
        return points

    origin = points.min(axis=0) - 0.025
    cells = np.floor((points - origin) / 0.05).astype(np.int64)
    _, groups, counts = np.unique(
        cells, axis=0, return_inverse=True, return_counts=True
    )
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, groups, points)
    return sums / counts[:, None]


def overlap(base, query, tree=None):
    """HOV-SG find_intersection_share: matched base points / query size, clipped."""
    if not len(base) or not len(query):
        return 0.0

    distance, _ = (tree if tree is not None else cKDTree(query)).query(
        base, distance_upper_bound=0.05
    )
    return min(float(np.isfinite(distance).sum()) / len(query), 1.0)


def prepare_evaluation(scene):
    geometry = {
        node: dict(item, points=np.asarray(item["points"]).reshape(-1, 3))
        for node, item in zip(scene["ids"], scene["geometry"])
    }
    gt_points = [downsample(room["points"]) for room in scene["rooms"]]
    floor_trees = {}
    for floor in {item["floor"] for item in geometry.values()}:
        mapped = np.concatenate(
            [item["points"] for item in geometry.values() if item["floor"] == floor]
        )
        floor_trees[floor] = cKDTree(mapped) if len(mapped) else None

    coverage = []
    for room, points in zip(scene["rooms"], gt_points):
        tree = floor_trees.get(room["floor"])
        if tree is None or not len(points):
            coverage.append(0.0)
        else:
            distance, _ = tree.query(points, distance_upper_bound=0.05)
            coverage.append(float(np.isfinite(distance).mean()))

    return dict(
        geometry=geometry,
        gt_points=gt_points,
        gt_trees=[cKDTree(points) for points in gt_points],
        coverage=float(np.mean(coverage)),
    )


def runtime_statistics(result):
    samples = result.get("runtime_samples_ms", [result["runtime_ms"]])
    lower, upper = np.percentile(samples, [25, 75])
    return dict(
        runtime_ms=result["runtime_ms"],
        runtime_iqr_ms=float(upper - lower),
        runtime_min_ms=float(min(samples)),
        runtime_max_ms=float(max(samples)),
    )


def region_overlaps(scene, nodes, workspace):
    geometry, gt_points = workspace["geometry"], workspace["gt_points"]
    rooms = scene["rooms"]
    floors = {geometry[node]["floor"] for node in nodes}
    cross_floor = len(floors) != 1
    if cross_floor:
        if "positions" not in scene or "floor_bounds" not in scene["metadata"]:
            raise ValueError(
                "A predicted region crosses floors; positions and floor bounds are required"
            )

        positions = dict(zip(scene["ids"], scene["positions"]))
        mean_height = np.mean([positions[node][2] for node in nodes])
        bounds = scene["metadata"]["floor_bounds"]
        floor = int(
            np.clip(
                np.searchsorted(bounds, mean_height, side="right") - 1,
                0,
                len(bounds) - 2,
            )
        )
    else:
        floor = next(iter(floors))

    points = downsample(np.concatenate([geometry[node]["points"] for node in nodes]))
    tree = cKDTree(points)
    precision_row, recall_row = np.zeros(len(rooms)), np.zeros(len(rooms))
    for j, room in enumerate(rooms):
        if floor == room["floor"]:
            precision_row[j] = overlap(gt_points[j], points, tree)
            recall_row[j] = overlap(points, gt_points[j], workspace["gt_trees"][j])

    return precision_row, recall_row, cross_floor, len(points)


def evaluate(scene, result, workspace=None):
    """HOV-SG room overlap reductions and labels of generated regions.

    Input geometry is already projected to a common floor plane. Floor IDs prevent
    overlapping storeys from matching. No labels are extrapolated under furniture.
    """
    rooms = scene["rooms"]
    if not rooms:
        raise ValueError("Ground-truth rooms must be nonempty")

    workspace = prepare_evaluation(scene) if workspace is None else workspace
    geometry = workspace["geometry"]
    precision_rows, recall_rows = [], []
    crossing = 0
    estimated = []
    # Parameter sweeps often produce identical node sets. Their geometry is fixed.
    cache = workspace.setdefault("cluster_overlaps", {})
    for cluster in result["clusters"]:
        nodes = tuple(sorted(cluster["nodes"]))
        if nodes in cache:
            precision_row, recall_row, cross_floor, size = cache[nodes]
        else:
            precision_row, recall_row, cross_floor, size = region_overlaps(
                scene, nodes, workspace
            )
            cache[nodes] = precision_row, recall_row, cross_floor, size

        precision_rows.append(precision_row)
        recall_rows.append(recall_row)
        crossing += int(cross_floor)
        estimated.append(size)

    precision = (
        np.stack(precision_rows) if precision_rows else np.zeros((0, len(rooms)))
    )
    recall = np.stack(recall_rows) if recall_rows else np.zeros((0, len(rooms)))
    from hydra_python.evaluation.native import score_room_overlaps

    sizes = [len(points) for points in workspace["gt_points"]]
    matched = score_room_overlaps(sizes, estimated, recall.T, precision.T)
    p = float(np.mean(matched.precisions)) if matched.precisions else 0.0
    r = float(np.mean(matched.recalls)) if matched.recalls else 0.0
    expected = {room["id"]: room["label"] for room in rooms}
    assigned = {
        node: cluster["label"]
        for cluster in result["clusters"]
        for node in cluster["nodes"]
    }
    labeled_nodes = [
        node for node, geom in geometry.items() if geom.get("room") in expected
    ]
    place_accuracy = (
        sum(
            assigned.get(node) == expected[geometry[node]["room"]]
            for node in labeled_nodes
        )
        / len(labeled_nodes)
        if labeled_nodes
        else 0.0
    )
    return dict(
        place_semantic_accuracy=place_accuracy,
        labeled_places=len(labeled_nodes),
        precision=p,
        recall=r,
        f1=2 * p * r / (p + r) if p + r else 0.0,
        floor_point_coverage=workspace["coverage"],
        cross_floor_regions=crossing,
        gt_regions=len(rooms),
        places=len(scene["ids"]),
        assigned_places=len(assigned),
        regions=len(result["clusters"]),
        **runtime_statistics(result),
    )
