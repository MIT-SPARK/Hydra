#include "hydra/openset/embedding_distances.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>

#include "hydra/utils/logging.h"

namespace hydra {

namespace {

const auto cosine_distance_registration =
    config::RegistrationWithConfig<EmbeddingDistance,
                                   CosineDistance,
                                   CosineDistance::Config>("cosine");
const auto l1_norm_registration =
    config::RegistrationWithConfig<EmbeddingDistance, L1Norm, L1Norm::Config>("l1");
const auto l2_norm_registration =
    config::RegistrationWithConfig<EmbeddingDistance, L2Norm, L2Norm::Config>("l2");
const auto lerf_score_registration =
    config::RegistrationWithConfig<EmbeddingDistance, LerfScore, LerfScore::Config>(
        "lerf");

}  // namespace

EmbeddingDistance::~EmbeddingDistance() = default;

void declare_config(CosineDistance::Config& config) {
  config::name("CosineDistance::Config");
  config::field(config.tolerance, "tolerance");
  config::check(config.tolerance, config::GT, 0.0, "tolerance");
}

void declare_config(L1Norm::Config&) { config::name("L1Norm::Config"); }

void declare_config(L2Norm::Config&) { config::name("L2Norm::Config"); }

CosineDistance::CosineDistance(const Config& config)
    : config(config::checkValid(config)) {}

float CosineDistance::dist(const FeatureVector& lhs, const FeatureVector& rhs) const {
  // map [-1, 1] to [0, 2]
  return 1.0f - score(lhs, rhs);
}

float CosineDistance::score(const FeatureVector& lhs, const FeatureVector& rhs) const {
  const auto divisor = std::max(lhs.norm() * rhs.norm(), config.tolerance);
  return lhs.dot(rhs) / divisor;
}

float L2Norm::dist(const FeatureVector& lhs, const FeatureVector& rhs) const {
  return (lhs.normalized() - rhs.normalized()).norm();
}

float L2Norm::score(const FeatureVector& lhs, const FeatureVector& rhs) const {
  // map [2, 0] to [0, 1]
  return 1.0f - 0.5f * dist(lhs, rhs);
}

float L1Norm::dist(const FeatureVector& lhs, const FeatureVector& rhs) const {
  return (lhs.normalized() - rhs.normalized()).lpNorm<1>();
}

float L1Norm::score(const FeatureVector& lhs, const FeatureVector& rhs) const {
  // map [2, 0] to [0, 1]
  return 1.0f - 0.5f * dist(lhs, rhs);
}

LerfScore::LerfScore(const Config& config) : config(config::checkValid(config)) {
  cannonical_ = config.cannonical_features.create();
}

float LerfScore::dist(const FeatureVector& lhs, const FeatureVector& rhs) const {
  // technically the softmax isn't a dist
  return 1.0f - score(lhs, rhs);
}

float LerfScore::score(const FeatureVector& lhs, const FeatureVector& rhs) const {
  CosineDistance::Config dot_config;
  dot_config.tolerance = config.tolerance;
  const CosineDistance dot_prod(dot_config);
  // score maps to cosine similiarity (for CosineDistance norm)
  const auto l_dot_r = std::exp(dot_prod.score(lhs, rhs));
  const auto scores = cannonical_->getScores(dot_prod, lhs);
  const auto divisor = (scores.array().exp() + l_dot_r);
  return (l_dot_r / divisor).minCoeff();
}

void declare_config(LerfScore::Config& config) {
  using namespace config;
  name("LerfScore::Config");
  field(config.cannonical_features, "cannonical_features");
  field(config.tolerance, "tolerance");
}

}  // namespace hydra
