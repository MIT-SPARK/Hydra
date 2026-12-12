"""Region evaluation of saved Hydra graphs, independent of reconstruction."""

import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from hydra_python.datasets.artifacts import load_result, write_json
from hydra_python.evaluation.config import EvaluationConfig
from hydra_python.evaluation.region_geometry import (
    Region,
    overlap_scores,
    place_footprint,
)
from hydra_python.evaluation.region_reference import region_reference


def _floor_bounds(reference):
    bounds = {}
    for room in reference:
        if room.floor_bounds is not None:
            bounds[room.floor] = room.floor_bounds
            continue

        lower, upper = bounds.get(room.floor, (room.lower, room.upper))
        bounds[room.floor] = min(lower, room.lower), max(upper, room.upper)

    return bounds


def _floor(height, bounds):
    candidates = [
        (abs(height - (lower + upper) / 2), floor)
        for floor, (lower, upper) in bounds.items()
        if lower - 0.2 <= height <= upper + 0.2
    ]
    return min(candidates)[1] if candidates else None


def _room_assignments(nodes, reference, bounds, tolerance):
    trees = [cKDTree(room.points) for room in reference]
    assignments = []
    for node in nodes:
        position = np.asarray(node.attributes.position)
        floor = _floor(position[2], bounds)
        candidates = [
            (float(tree.query(position[:2])[0]), index)
            for index, (room, tree) in enumerate(zip(reference, trees))
            if room.floor == floor
            and room.lower - tolerance <= position[2] <= room.upper + tolerance
        ]
        closest = min(candidates) if candidates else None
        assignments.append(closest[1] if closest and closest[0] <= tolerance else None)

    return assignments


def _queries(directory):
    pipeline = json.loads((directory / "pipeline.json").read_text())
    clustering = (
        pipeline.get("backend", {})
        .get("update_functors", {})
        .get("regions", {})
        .get("clustering", {})
    )
    queries = clustering.get("queries", {})
    return queries.get("names", []), np.asarray(
        queries.get("embeddings", []), dtype=float
    )


def _semantic_scores(nodes, reference, assignments, names, queries):
    if not names:
        return {"accuracy": None, "feature_coverage": 0.0, "rooms": []}

    if queries.ndim != 2 or len(queries) != len(names):
        raise ValueError("Saved query names and embeddings must agree")

    norms = np.linalg.norm(queries, axis=1)
    if not np.isfinite(queries).all() or np.any(norms == 0):
        raise ValueError("Saved query embeddings must be finite and nonzero")

    queries = queries / norms[:, None]
    rows = []
    for index, room in enumerate(reference):
        features = []
        for node, assigned in zip(nodes, assignments):
            if assigned != index:
                continue

            feature = np.asarray(node.attributes.semantic_feature).reshape(-1)
            if feature.size == 0 or np.linalg.norm(feature) == 0:
                continue

            if feature.shape != (queries.shape[1],) or not np.isfinite(feature).all():
                raise ValueError("Place features must match the saved query embeddings")

            features.append(feature)

        mean = np.mean(features, axis=0) if features else None
        label = None
        if mean is not None and np.linalg.norm(mean) > 0:
            label = names[int(np.argmax(queries @ mean))]

        rows.append({"id": room.id, "reference": room.category, "predicted": label})

    labeled = [row for row in rows if row["reference"] is not None]
    return {
        "accuracy": sum(row["predicted"] == row["reference"] for row in labeled)
        / len(labeled)
        if labeled
        else None,
        "feature_coverage": sum(row["predicted"] is not None for row in rows)
        / len(rows),
        "method": "mean_place_feature_cosine",
        "rooms": rows,
    }


def evaluator_fingerprint():
    """Identify the installed Python evaluation implementation."""
    identity = hashlib.sha256()
    for source in sorted(Path(__file__).parent.glob("*.py")):
        identity.update(source.name.encode())
        identity.update(source.read_bytes())

    return identity.hexdigest()


class RegionEvaluation:
    """Reuse a saved graph's geometry and annotations across clustering comparisons."""

    def __init__(self, directory, *, task=None, graph=None):
        self.directory = Path(directory)
        self.task = (
            task
            if task is not None
            else json.loads((self.directory / "task.json").read_text())
        )
        self.graph = graph if graph is not None else load_result(self.directory)
        self.config = EvaluationConfig.model_validate(
            self.task.get("evaluation") or {}
        ).regions
        self.reference, path = region_reference(self.task, self.config)
        self.floor_bounds = _floor_bounds(self.reference)
        self.reference_path = path
        self.reference_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        expected = self.task.get("provenance", {}).get("region_reference_sha256")
        if expected is not None and expected != self.reference_hash:
            raise ValueError("Region reference changed since task planning")

        self.nodes = list(self.graph.get_layer("PLACES").nodes)
        self.footprints = [
            place_footprint(node.attributes, self.config.resolution_m)
            for node in self.nodes
        ]
        self.assignments = _room_assignments(
            self.nodes,
            self.reference,
            self.floor_bounds,
            self.config.assignment_tolerance_m,
        )
        self.names, self.queries = _queries(self.directory)
        if self.task["scene"]["dataset"] == "mp3d":
            from hydra_python.evaluation.mp3d import ROOM_ALIASES

            self.names = [ROOM_ALIASES.get(name, name) for name in self.names]

    def _predictions(self, clusters):
        indices = {node.id.value: index for index, node in enumerate(self.nodes)}
        predicted = []
        crossing = 0
        assigned = set()
        for cluster in clusters:
            members = [indices[node] for node in cluster["nodes"]]
            if (
                not members
                or len(set(members)) != len(members)
                or assigned.intersection(members)
            ):
                raise ValueError(
                    "Predicted regions must have nonempty, disjoint place sets"
                )

            assigned.update(members)
            heights = [
                float(self.nodes[index].attributes.position[2]) for index in members
            ]
            floors = {_floor(height, self.floor_bounds) for height in heights}
            crossing += len(floors - {None}) > 1
            points = np.unique(
                np.concatenate([self.footprints[index] for index in members]), axis=0
            )
            predicted.append(
                Region(
                    cluster["id"],
                    cluster.get("category"),
                    _floor(np.mean(heights), self.floor_bounds),
                    points,
                    min(heights),
                    max(heights),
                )
            )

        return predicted, int(crossing), assigned

    def _graph_clusters(self):
        clusters = {}
        for node in self.nodes:
            parent = node.get_parent()
            if parent is None:
                continue

            if parent not in clusters:
                label = self.graph.get_node(parent).attributes.semantic_label
                category = (
                    self.names[label - 1] if 0 < label <= len(self.names) else None
                )
                clusters[parent] = {"id": parent, "nodes": [], "category": category}

            clusters[parent]["nodes"].append(node.id.value)

        return list(clusters.values())

    def score(self, clusters=None):
        """Score native graph regions or an explicit partition of its places."""
        clusters = self._graph_clusters() if clusters is None else clusters
        predicted, crossing, assigned = self._predictions(clusters)
        scores, overlaps = overlap_scores(self.reference, predicted)
        coverage = []
        for room in self.reference:
            candidates = [
                points
                for node, points in zip(self.nodes, self.footprints)
                if _floor(node.attributes.position[2], self.floor_bounds) == room.floor
            ]
            points = np.concatenate(candidates) if candidates else np.empty((0, 2))
            distances, _ = cKDTree(points).query(room.points, distance_upper_bound=0.05)
            coverage.append(float(np.isfinite(distances).mean()))

        categories = {
            node: cluster.get("category")
            for cluster in clusters
            for node in cluster["nodes"]
        }
        labeled = [
            (node, self.reference[index].category)
            for node, index in zip(self.nodes, self.assignments)
            if index is not None and self.reference[index].category is not None
        ]
        return {
            "scene": self.task["scene"]["scene_id"],
            "dataset": self.task["scene"]["dataset"],
            "evaluator_sha256": evaluator_fingerprint(),
            "reference": str(self.reference_path),
            "reference_sha256": self.reference_hash,
            "geometry": "native_place_footprints",
            "resolution_m": self.config.resolution_m,
            "overlap_radius_m": 0.05,
            "query_names": self.names,
            "embedding_model": self.task.get("embeddings", {}).get("model_name"),
            "hovsg_overlap": scores,
            "cross_floor_regions": crossing,
            "places": len(self.nodes),
            "assigned_places": len(assigned),
            "reference_coverage": float(np.mean(coverage)),
            "place_semantic_accuracy": sum(
                categories.get(node.id.value) == category for node, category in labeled
            )
            / len(labeled)
            if labeled
            else None,
            "gt_room_semantics": _semantic_scores(
                self.nodes, self.reference, self.assignments, self.names, self.queries
            ),
        }, self._samples(predicted, overlaps, coverage)

    def _samples(self, predicted, overlaps, coverage):
        mapped = (
            np.concatenate(self.footprints) if self.footprints else np.empty((0, 2))
        )
        return {
            **overlaps,
            "reference_ids": np.array(
                [room.id for room in self.reference], dtype=np.uint64
            ),
            "predicted_ids": np.array([room.id for room in predicted], dtype=np.uint64),
            "reference_coverage": np.array(coverage),
            "place_points": mapped,
            "place_ids": np.array(
                [node.id.value for node in self.nodes], dtype=np.uint64
            ),
            "place_offsets": np.cumsum(
                [0, *(len(points) for points in self.footprints)]
            ),
            "reference_points": np.concatenate(
                [room.points for room in self.reference]
            ),
            "reference_offsets": np.cumsum(
                [0, *(len(room.points) for room in self.reference)]
            ),
            "reference_floors": np.array([room.floor for room in self.reference]),
            "predicted_points": np.concatenate([room.points for room in predicted])
            if predicted
            else np.empty((0, 2)),
            "predicted_offsets": np.cumsum(
                [0, *(len(room.points) for room in predicted)]
            ),
            "predicted_floors": np.array([str(room.floor) for room in predicted]),
        }


def evaluate_region_result(directory):
    """Write region metrics and overlap diagnostics for one saved dataset result."""
    evaluation = RegionEvaluation(directory)
    report, samples = evaluation.score()
    write_json(evaluation.directory / "region_metrics.json", report)
    np.savez_compressed(evaluation.directory / "region_evaluation.npz", **samples)
    return report


def plot_region_result(directory):
    """Save reference and predicted footprint plots per floor beside region metrics."""
    import matplotlib.pyplot as plt

    directory = Path(directory)
    with np.load(directory / "region_evaluation.npz") as samples:
        floors = sorted(
            set(samples["reference_floors"].astype(str))
            | set(samples["predicted_floors"])
        )
        figure, axes = plt.subplots(
            len(floors), 2, squeeze=False, figsize=(10, 4 * len(floors))
        )
        for column, group in enumerate(("reference", "predicted")):
            offsets = samples[group + "_offsets"]
            for index, floor in enumerate(samples[group + "_floors"].astype(str)):
                points = samples[group + "_points"][offsets[index] : offsets[index + 1]]
                axes[floors.index(floor), column].scatter(
                    *points.T, s=1, label=str(samples[group + "_ids"][index])
                )

            for floor, row in zip(floors, axes):
                row[column].set(title=f"{group}: floor {floor}", aspect="equal")

        figure.tight_layout()
        figure.savefig(directory / "regions.png", dpi=160)
        plt.close(figure)
