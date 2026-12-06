#include <config_utilities/parsing/yaml.h>
#include <gtest/gtest.h>

#include "hydra/openset/embedding_pooling.h"

namespace hydra {

TEST(FactoryRegistration, CreatesBuiltinPoolingWithoutConcreteReferences) {
  const auto pooling =
      config::createFromYaml<FeaturePooling>(YAML::Load("{type: mean}"));
  ASSERT_NE(pooling, nullptr);

  FeatureGroup features(2, 2);
  features << 1, 5, 3, 7;
  FeaturePooling::WeightVector weights(2);
  weights << 1, 3;

  const auto result = pooling->pool(features, weights);
  ASSERT_EQ(result.size(), 2);
  EXPECT_FLOAT_EQ(result[0], 3);
  EXPECT_FLOAT_EQ(result[1], 5);
}

}  // namespace hydra
