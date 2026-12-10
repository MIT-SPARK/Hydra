"""Evaluate Hydra graphs, navigation coverage, and recorded processing rates."""

from hydra_python import BINDINGS_ERROR as _BINDINGS_ERROR
from hydra_python.evaluation.config import CentroidAssociation as CentroidAssociation
from hydra_python.evaluation.config import EvaluationConfig as EvaluationConfig
from hydra_python.evaluation.config import IoUAssociation as IoUAssociation
from hydra_python.evaluation.config import TrajectoryConfig as TrajectoryConfig
from hydra_python.evaluation.geometry import assign_places as assign_places
from hydra_python.evaluation.geometry import connectivity_scores as connectivity_scores
from hydra_python.evaluation.geometry import navmesh_support as navmesh_support
from hydra_python.evaluation.geometry import sample_mesh as sample_mesh
from hydra_python.evaluation.mp3d import evaluate_mp3d as evaluate_mp3d
from hydra_python.evaluation.mp3d import plot_mp3d_result as plot_mp3d_result
from hydra_python.evaluation.object_results import (
    evaluate_object_result as evaluate_object_result,
)
from hydra_python.evaluation.objects import Object as Object
from hydra_python.evaluation.objects import graph_objects as graph_objects
from hydra_python.evaluation.objects import match_objects as match_objects
from hydra_python.evaluation.objects import object_scores as object_scores
from hydra_python.evaluation.regions import region_scores as region_scores
from hydra_python.evaluation.timing import collect_timing_info as collect_timing_info
from hydra_python.evaluation.timing import processing_rates as processing_rates
from hydra_python.evaluation.trajectory import graph_trajectory as graph_trajectory
from hydra_python.evaluation.trajectory import read_trajectory as read_trajectory
from hydra_python.evaluation.trajectory import trajectory_scores as trajectory_scores

if _BINDINGS_ERROR is None:
    from hydra_python._hydra_bindings.eval import PlaceEvaluator as PlaceEvaluator
    from hydra_python._hydra_bindings.eval import PlaceMetrics as PlaceMetrics
    from hydra_python._hydra_bindings.eval import RoomEvaluator as RoomEvaluator
    from hydra_python._hydra_bindings.eval import (
        RoomEvaluatorConfig as RoomEvaluatorConfig,
    )
    from hydra_python._hydra_bindings.eval import RoomGeometry as RoomGeometry
    from hydra_python._hydra_bindings.eval import RoomMetrics as RoomMetrics
    from hydra_python._hydra_bindings.eval import score_rooms as score_rooms
