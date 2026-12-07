"""Evaluation tools for Hydra scene graphs."""

import numpy as np


def connectivity_scores(node_levels, edges, expected_connections):
    """Recall of reachable floor pairs, keyed by navmesh island and floor IDs."""
    from itertools import combinations

    adjacent = {node: set() for node in node_levels}
    for source, target in edges:
        adjacent[source].add(target)
        adjacent[target].add(source)

    remaining = set(node_levels)
    recovered = set()
    components = 0
    while remaining:
        pending = [remaining.pop()]
        levels = {}
        while pending:
            current = pending.pop()
            level = node_levels[current]
            if level is not None:
                island, floor = level
                levels.setdefault(island, set()).add(floor)

            unseen = adjacent[current] & remaining
            remaining.difference_update(unseen)
            pending.extend(unseen)

        for island, floors in levels.items():
            recovered.update(
                (island, first, second)
                for first, second in combinations(sorted(floors), 2)
            )

        components += 1

    expected = set(expected_connections)
    return {
        "components": components,
        "expected_floor_connections": len(expected),
        "recovered_floor_connections": len(expected & recovered),
        "floor_connection_recall": len(expected & recovered) / len(expected)
        if expected
        else None,
    }


def sample_navmesh(vertices, faces, count=30000, seed=42):
    """Uniform samples over triangle area; each sample has equal area weight."""
    triangles = np.asarray(vertices)[np.asarray(faces).reshape(-1, 3)]
    areas = (
        np.linalg.norm(
            np.cross(
                triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
            ),
            axis=1,
        )
        / 2
    )
    if areas.sum() <= 0:
        raise ValueError("Navigation mesh has no positive-area triangles")

    rng = np.random.default_rng(seed)
    chosen = triangles[rng.choice(len(triangles), count, p=areas / areas.sum())]
    uv = rng.random((count, 2))
    reflected = uv.sum(axis=1) > 1
    uv[reflected] = 1 - uv[reflected]
    return (
        chosen[:, 0]
        + uv[:, :1] * (chosen[:, 1] - chosen[:, 0])
        + uv[:, 1:] * (chosen[:, 2] - chosen[:, 0])
    )


def assign_places(points, places, height_tolerance=0.2):
    """Assign graph IDs to footprint samples; graph ID zero means unassigned."""
    from shapely import contains_xy
    from shapely.geometry import Polygon

    result = np.zeros(len(points), dtype=np.int64)
    best = np.full(len(points), np.inf)
    for place in places:
        polygon = Polygon(place["boundary"])
        dz = np.abs(points[:, 2] - place["height"])
        candidates = np.flatnonzero((dz <= height_tolerance) & (dz < best))
        inside = contains_xy(polygon, points[candidates, 0], points[candidates, 1])
        matched = candidates[inside]
        result[matched] = place["id"]
        best[matched] = dz[matched]

    return result


def navmesh_support(points, vertices, faces, height_tolerance=0.2):
    """Check support against triangle planes, preserving overlapping levels."""
    supported = np.zeros(len(points), dtype=bool)
    for triangle in np.asarray(vertices)[np.asarray(faces).reshape(-1, 3)]:
        first = triangle[1] - triangle[0]
        second = triangle[2] - triangle[0]
        matrix = np.array([first[:2], second[:2]]).T
        if abs(np.linalg.det(matrix)) < 1e-10:
            continue

        lower = triangle[:, :2].min(axis=0)
        upper = triangle[:, :2].max(axis=0)
        candidates = np.flatnonzero(
            ~supported
            & (points[:, :2] >= lower).all(axis=1)
            & (points[:, :2] <= upper).all(axis=1)
        )
        uv = (points[candidates, :2] - triangle[0, :2]) @ np.linalg.inv(matrix).T
        heights = triangle[0, 2] + uv[:, 0] * first[2] + uv[:, 1] * second[2]
        inside = (
            (uv >= -1e-8).all(axis=1)
            & (uv.sum(axis=1) <= 1 + 1e-8)
            & (np.abs(points[candidates, 2] - heights) <= height_tolerance)
        )
        supported[candidates[inside]] = True

    return supported


def footprint_samples(places, count=10000, seed=42):
    from shapely import contains_xy
    from shapely.geometry import Polygon

    rng = np.random.default_rng(seed)
    polygons = [Polygon(place["boundary"]) for place in places]
    areas = np.array([polygon.area for polygon in polygons])
    if not len(areas) or areas.sum() == 0:
        return np.empty((0, 3))

    counts = rng.multinomial(count, areas / areas.sum())
    points = []
    for place, polygon, number in zip(places, polygons, counts):
        remaining = number
        lower = np.array(polygon.bounds[:2])
        upper = np.array(polygon.bounds[2:])
        while remaining:
            candidates = rng.uniform(lower, upper, size=(max(32, remaining * 2), 2))
            accepted = candidates[
                contains_xy(polygon, candidates[:, 0], candidates[:, 1])
            ][:remaining]
            points.extend(
                np.column_stack((accepted, np.full(len(accepted), place["height"])))
            )
            remaining -= len(accepted)

    return np.array(points)
