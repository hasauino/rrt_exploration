#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <string>
#include <vector>

#include "grids.hpp"
#include "rrt_exploration/rrt.hpp"

using rrt_exploration::Point2D;
using rrt_exploration::Rrt;

namespace
{
// Unknown on the right, with a pillar in the middle
const auto kRoom = draw(
  {
    "##########??",
    "#.........??",
    "#.........??",
    "#....#....??",
    "#.........??",
    "#.........??",
    "##########??",
  });
}  // namespace

TEST(Rrt, BranchesAreNotLongerThanEta)
{
  Rrt tree{{.eta = 2.0}, 1};
  tree.add_root({1.5, 1.5});
  EXPECT_FALSE(tree.grow_towards(kRoom, {1.5, 5.5}));
  ASSERT_EQ(tree.nodes().size(), 2u);
  EXPECT_NEAR(tree.nodes()[1].position.x, 1.5, 1e-9);
  EXPECT_NEAR(tree.nodes()[1].position.y, 3.5, 1e-9);
  EXPECT_EQ(tree.nodes()[1].parent, 0u);
}

TEST(Rrt, GrowsStraightDown)
{
  // The ROS 1 version always went up when the sample was exactly above or below.
  Rrt tree{{.eta = 1.0}, 1};
  tree.add_root({1.5, 5.5});
  tree.grow_towards(kRoom, {1.5, 1.5});
  ASSERT_EQ(tree.nodes().size(), 2u);
  EXPECT_NEAR(tree.nodes()[1].position.y, 4.5, 1e-9);
}

TEST(Rrt, ObstaclesBlockBranches)
{
  Rrt tree{{.eta = 20.0}, 1};
  tree.add_root({3.5, 3.5});
  EXPECT_FALSE(tree.grow_towards(kRoom, {11.5, 3.5}));
  EXPECT_EQ(tree.nodes().size(), 1u);
}

TEST(Rrt, ReturnsTheLastFreePointBeforeUnexploredSpace)
{
  Rrt tree{{.eta = 20.0}, 1};
  tree.add_root({6.5, 1.5});
  const auto frontier = tree.grow_towards(kRoom, {15.0, 1.5});
  ASSERT_TRUE(frontier);
  EXPECT_GT(frontier->x, 9.0);
  EXPECT_LT(frontier->x, 10.0);
  EXPECT_NEAR(frontier->y, 1.5, 1e-9);
  EXPECT_EQ(tree.nodes().size(), 1u);
}

TEST(Rrt, TheEdgeOfTheMapIsAFrontier)
{
  const auto grid = draw({"......", "......", "......", "......", "......", "......"});
  Rrt tree{{.eta = 20.0}, 1};
  tree.add_root({2.5, 2.5});
  const auto frontier = tree.grow_towards(grid, {2.5, 9.0});
  ASSERT_TRUE(frontier);
  EXPECT_LT(frontier->y, 6.0);  // still on the map, so that Nav2 accepts it
}

TEST(Rrt, FindsTheOnlyExitAndStaysSmall)
{
  // Closed, except for a door on the right
  const auto grid = draw(
  {
    "###################",
    "#.................#",
    "#.................#",
    "#..................",
    "#..................",
    "#..................",
    "#.................#",
    "#.................#",
    "###################",
    }, 0.5f);
  Rrt tree{{.eta = 1.0, .min_node_spacing = 0.5, .sampling_padding = 1.0}, 7};
  tree.add_root({1.0, 1.0});
  int found = 0;
  for (int i = 0; i < 5000; ++i) {
    if (const auto frontier = tree.grow(grid)) {
      ++found;
      EXPECT_GT(frontier->x, 8.5);
      EXPECT_GT(frontier->y, 1.4);
      EXPECT_LT(frontier->y, 3.1);
    }
  }
  EXPECT_GT(found, 0);
  // 8.5 m x 3.5 m of free space, and no two nodes within 0.5 m
  EXPECT_LT(tree.nodes().size(), 200u);
}

TEST(Rrt, GrowsFromTheClosestNode)
{
  const auto grid = draw(std::vector<std::string>(40, std::string(60, '.')));
  Rrt tree{{.eta = 1.0, .min_node_spacing = 0.5}, 3};
  tree.add_root({5.0, 5.0});
  std::mt19937 random{4};
  std::uniform_real_distribution<double> position{-3.0, 63.0};  // Also outside the map
  std::size_t added = 0;
  for (int i = 0; i < 4000; ++i) {
    const double x = position(random);
    const Point2D sample{x, position(random)};
    const auto before = tree.nodes();
    tree.grow_towards(grid, sample);
    if (tree.nodes().size() > before.size()) {
      ++added;
      const auto closest = std::min_element(
        before.begin(), before.end(), [&](const Rrt::Node & a, const Rrt::Node & b) {
          return distance(a.position, sample) < distance(b.position, sample);
        });
      ASSERT_EQ(tree.nodes().back().parent, static_cast<std::size_t>(closest - before.begin()));
    }
    if (i % 1000 == 999) {
      tree.prune(grid);
    }
  }
  EXPECT_GT(added, 500u);
}

TEST(Rrt, PruneKeepsTheOtherNodes)
{
  Rrt tree{{.eta = 1.0}, 1};
  tree.add_root({1.5, 1.5});
  tree.grow_towards(kRoom, {2.5, 1.5});
  tree.grow_towards(kRoom, {3.5, 1.5});
  ASSERT_EQ(tree.nodes().size(), 3u);

  // The middle node is now in an obstacle
  tree.prune(draw({".....", ".....", ".....", ".....", ".....", "..#..", "....."}));
  ASSERT_EQ(tree.nodes().size(), 2u);
  EXPECT_NEAR(tree.nodes()[1].position.x, 3.5, 1e-9);
  EXPECT_FALSE(tree.nodes()[1].parent);
}
