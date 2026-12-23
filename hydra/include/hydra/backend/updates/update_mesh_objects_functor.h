#pragma once

#include "hydra/backend/updates/generic_update_functor.h"
#include "hydra/utils/object_geometry_sampler.h"

namespace hydra {

//! Reconcile object geometry stored without background-mesh vertex indices.
struct UpdateMeshObjectsFunctor : public GenericUpdateFunctor {
  struct Config : GenericUpdateFunctor::Config {
    Config();

    //! Bounding-box type fitted to combined world-frame geometry.
    spark_dsg::BoundingBox::Type bounding_box_type = spark_dsg::BoundingBox::Type::AABB;
    ObjectGeometrySampler::Config geometry_sampling;
  };

  explicit UpdateMeshObjectsFunctor(const Config& config);

  AttrPtr mergeAttributes(const Graph& unmerged, const MergeIds& nodes) const override;

 private:
  const spark_dsg::BoundingBox::Type bounding_box_type_;
  const ObjectGeometrySampler geometry_sampler_;
};

void declare_config(UpdateMeshObjectsFunctor::Config& config);

}  // namespace hydra
