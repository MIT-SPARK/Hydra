"""Evaluation tools for Hydra scene graphs."""

import numpy as np


def connectivity_scores(node_levels, edges, expected_connections):
    """Recall of reachable floor pairs, keyed by navmesh island and floor IDs."""
    from itertools import combinations

    import networkx as nx

    graph = nx.Graph(edges)
    graph.add_nodes_from(node_levels)
    components = list(nx.connected_components(graph))
    levels = {}
    for index, component in enumerate(components):
        for node in component:
            if node_levels[node] is None:
                continue

            island, floor = node_levels[node]
            levels.setdefault((index, island), set()).add(floor)

    recovered = {
        (island, first, second)
        for (_, island), floors in levels.items()
        for first, second in combinations(sorted(floors), 2)
    }
    expected = set(expected_connections)
    recovered_count = len(expected & recovered)
    recall = recovered_count / len(expected) if expected else None
    return {
        "components": len(components),
        "expected_floor_connections": len(expected),
        "recovered_floor_connections": recovered_count,
        "floor_connection_recall": recall,
    }


def sample_mesh(vertices, faces, count=30000, seed=42):
    """Uniform samples over triangle area; each sample has equal area weight."""
    from trimesh.triangles import area

    triangles = np.asarray(vertices)[np.asarray(faces).reshape(-1, 3)]
    areas = area(triangles)
    total_area = areas.sum()
    if total_area <= 0:
        raise ValueError("Mesh has no positive-area triangles")

    rng = np.random.default_rng(seed)
    probabilities = areas / total_area
    indices = rng.choice(len(triangles), count, p=probabilities)
    chosen = triangles[indices]
    uv = rng.random((count, 2))
    reflected = uv.sum(axis=1) > 1
    uv[reflected] = 1 - uv[reflected]
    first_offsets = uv[:, :1] * (chosen[:, 1] - chosen[:, 0])
    second_offsets = uv[:, 1:] * (chosen[:, 2] - chosen[:, 0])
    return chosen[:, 0] + first_offsets + second_offsets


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
    """Check vertical support against triangle planes, retaining overlapping levels."""
    from trimesh import Trimesh

    points = np.asarray(points).reshape(-1, 3)
    supported = np.zeros(len(points), dtype=bool)
    if not len(points) or not len(faces):
        return supported

    mesh = Trimesh(vertices=vertices, faces=faces, process=False)
    origins = points + [0, 0, height_tolerance]
    hits, rays, _ = mesh.ray.intersects_location(
        origins, np.tile([0, 0, -1], (len(points), 1))
    )
    if not len(hits):
        return supported

    supported[rays[np.abs(hits[:, 2] - points[rays, 2]) <= height_tolerance + 1e-8]] = (
        True
    )
    return supported


def footprint_samples(places, count=10000, seed=42):
    """Sample place footprints in proportion to area at their world heights."""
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
            inside = contains_xy(polygon, candidates[:, 0], candidates[:, 1])
            accepted = candidates[inside][:remaining]
            heights = np.full(len(accepted), place["height"])
            points.extend(np.column_stack((accepted, heights)))
            remaining -= len(accepted)

    return np.array(points)
