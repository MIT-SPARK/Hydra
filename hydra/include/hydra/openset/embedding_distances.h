#pragma once
#include <config_utilities/virtual_config.h>

#include <Eigen/Dense>

#include "hydra/openset/embedding_group.h"

namespace hydra {

struct EmbeddingDistance {
  virtual ~EmbeddingDistance() = default;

  inline float operator()(const FeatureVector& lhs, const FeatureVector& rhs) const {
    return score(lhs, rhs);
  }

  virtual float dist(const FeatureVector& lhs, const FeatureVector& rhs) const = 0;

  virtual float score(const FeatureVector& lhs, const FeatureVector& rhs) const = 0;
};

struct CosineDistance : EmbeddingDistance {
  struct Config {
    float tolerance = 1.0e-9f;
  };

  explicit CosineDistance() : CosineDistance(Config()) {}

  explicit CosineDistance(const Config& config);

  float dist(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  float score(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  const Config config;
};

void declare_config(CosineDistance::Config& config);

struct L1Norm : public EmbeddingDistance {
  struct Config {};

  explicit L1Norm(const Config& = {}) {}

  float dist(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  float score(const FeatureVector& lhs, const FeatureVector& rhs) const override;
};

void declare_config(L1Norm::Config&);

struct L2Norm : public EmbeddingDistance {
  struct Config {};

  explicit L2Norm(const Config& = {}) {}

  float dist(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  float score(const FeatureVector& lhs, const FeatureVector& rhs) const override;
};

void declare_config(L2Norm::Config&);

struct LerfScore : public EmbeddingDistance {
  struct Config {
    config::VirtualConfig<EmbeddingGroup> cannonical_features;
    float tolerance = 1.0e-9f;
  };

  explicit LerfScore(const Config& config);

  float dist(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  float score(const FeatureVector& lhs, const FeatureVector& rhs) const override;

  const Config config;

 private:
  std::unique_ptr<EmbeddingGroup> cannonical_;
};

void declare_config(LerfScore::Config& config);

}  // namespace hydra
