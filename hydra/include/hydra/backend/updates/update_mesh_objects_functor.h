#pragma once

#include "hydra/backend/updates/generic_update_functor.h"

namespace hydra {

//! Reconcile object geometry stored without background-mesh vertex indices.
struct UpdateMeshObjectsFunctor : public GenericUpdateFunctor {
  struct Config : GenericUpdateFunctor::Config {
    Config();

    //! Bounding-box type fitted to combined world-frame geometry.
    spark_dsg::BoundingBox::Type bounding_box_type = spark_dsg::BoundingBox::Type::AABB;
  };

  explicit UpdateMeshObjectsFunctor(const Config& config);

  AttrPtr mergeAttributes(const Graph& unmerged, const MergeIds& nodes) const override;

 private:
  const spark_dsg::BoundingBox::Type bounding_box_type_;
};

void declare_config(UpdateMeshObjectsFunctor::Config& config);

}  // namespace hydra
