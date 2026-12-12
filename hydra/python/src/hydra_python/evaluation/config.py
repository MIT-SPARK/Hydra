"""Validated evaluation settings shared by planning, recording, and scoring."""

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field


class EvaluationSettings(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class IoUAssociation(EvaluationSettings):
    method: Literal["iou"] = "iou"
    threshold: float = Field(default=0.1, gt=0, le=1)


class CentroidAssociation(EvaluationSettings):
    method: Literal["centroid"] = "centroid"
    threshold: float = Field(gt=0)


Association = Annotated[
    IoUAssociation | CentroidAssociation, Field(discriminator="method")
]


class RegionEvaluationConfig(EvaluationSettings):
    reference: str | None = None
    resolution_m: float = Field(default=0.05, gt=0)
    assignment_tolerance_m: float = Field(default=0.1, gt=0)


class EvaluationConfig(EvaluationSettings):
    floor_labels: list[int] = Field(default_factory=list)
    object_bounds: bool = False
    object_stride: int = Field(default=4, ge=1, strict=True)
    object_surface_resolution: float = Field(default=0, ge=0)
    object_association: Association = Field(default_factory=IoUAssociation)
    regions: RegionEvaluationConfig = Field(default_factory=RegionEvaluationConfig)


class TrajectoryConfig(EvaluationSettings):
    agent: str = Field(default="a", min_length=1, max_length=1)
    alignment: Literal["se3", "origin", "none"] = "se3"
    max_time_diff_s: float = Field(default=0.01, gt=0)
