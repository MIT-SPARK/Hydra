"""Evaluate Hydra graphs, navigation coverage, and recorded processing rates."""

from hydra_python.evaluation.geometry import (
    assign_places,
    connectivity_scores,
    navmesh_support,
    sample_navmesh,
)
from hydra_python.evaluation.mp3d import evaluate_mp3d, plot_mp3d_result
from hydra_python.evaluation.object_results import evaluate_object_result
from hydra_python.evaluation.objects import (
    box_iou,
    find_object_matches,
    object_box_diagnostics,
    object_scores,
    score_objects,
)
from hydra_python.evaluation.regions import region_scores
from hydra_python.evaluation.timing import (
    collect_timing_info,
    compute_timing_statistics,
    processing_rates,
)

__all__ = [
    "assign_places",
    "connectivity_scores",
    "navmesh_support",
    "sample_navmesh",
    "evaluate_mp3d",
    "evaluate_object_result",
    "plot_mp3d_result",
    "box_iou",
    "object_scores",
    "object_box_diagnostics",
    "region_scores",
    "find_object_matches",
    "score_objects",
    "collect_timing_info",
    "compute_timing_statistics",
    "processing_rates",
]
