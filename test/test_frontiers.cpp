#include <gtest/gtest.h>

#include "grids.hpp"
#include "rrt_exploration/opencv_frontiers.hpp"

using rrt_exploration::find_frontiers;
using rrt_exploration::Grid;

TEST(OpencvFrontiers, FindsTheEdgeOfUnknownSpace)
{
  const auto grid = draw(
  {
    "################",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "#...........????",
    "################",
    });
  const auto frontiers = find_frontiers(grid);
  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_NEAR(frontiers[0].x, 11.5, 1e-9);
  EXPECT_NEAR(frontiers[0].y, 6.0, 1.0);
  EXPECT_EQ(grid.cell_at(frontiers[0]), Grid::Cell::Free);
}

TEST(OpencvFrontiers, TheEdgeOfTheMapCounts)
{
  const auto grid = draw(
    {"########", "#.......", "#.......", "#.......", "#.......", "#.......", "#.......",
      "#.......", "#.......", "#.......", "########"});
  const auto frontiers = find_frontiers(grid);
  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_NEAR(frontiers[0].x, 7.5, 1e-9);
}

TEST(OpencvFrontiers, NothingInAClosedRoom)
{
  EXPECT_TRUE(find_frontiers(draw({"#####", "#...#", "#...#", "#...#", "#####"})).empty());
}
