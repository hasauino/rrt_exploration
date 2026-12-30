#include <gtest/gtest.h>

#include "rrt_exploration/mean_shift.hpp"

using rrt_exploration::mean_shift;

TEST(MeanShift, HandlesFewPoints)
{
  EXPECT_TRUE(mean_shift({}, 0.3).empty());
  const auto one = mean_shift({{1.0, 2.0}}, 0.3);
  ASSERT_EQ(one.size(), 1u);
  EXPECT_DOUBLE_EQ(one[0].x, 1.0);
  EXPECT_DOUBLE_EQ(one[0].y, 2.0);
}

TEST(MeanShift, SeparatesClustersAndPutsTheBiggestFirst)
{
  const auto centers = mean_shift(
    {{5.0, 5.0}, {5.1, 5.0}, {0.0, 0.0}, {0.1, 0.0}, {0.0, 0.1}, {0.1, 0.1}}, 0.3);
  ASSERT_EQ(centers.size(), 2u);
  EXPECT_NEAR(centers[0].x, 0.05, 1e-9);
  EXPECT_NEAR(centers[0].y, 0.05, 1e-9);
  EXPECT_NEAR(centers[1].x, 5.05, 1e-9);
}

TEST(MeanShift, CentersAreABandwidthApart)
{
  std::vector<rrt_exploration::Point2D> line;
  for (int i = 0; i < 100; ++i) {
    line.push_back({0.02 * i, 0.0});
  }
  const auto centers = mean_shift(line, 0.3);
  EXPECT_GE(centers.size(), 2u);
  for (std::size_t i = 0; i < centers.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      EXPECT_GE(distance(centers[i], centers[j]), 0.3);
    }
  }
}
