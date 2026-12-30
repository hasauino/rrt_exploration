#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>

#include "grids.hpp"
#include "rrt_exploration/grid.hpp"

using rrt_exploration::Grid;
using rrt_exploration::is_valid;

namespace
{
// 3 x 2 cells of 0.5 m, so it spans x: [-1.0, 0.5) and y: [-2.0, -1.0) when not rotated.
std::shared_ptr<nav_msgs::msg::OccupancyGrid> make_msg(double yaw = 0.0)
{
  auto grid = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  grid->info.resolution = 0.5f;
  grid->info.width = 3;
  grid->info.height = 2;
  grid->info.origin.position.x = -1.0;
  grid->info.origin.position.y = -2.0;
  grid->info.origin.orientation.z = std::sin(yaw / 2);
  grid->info.origin.orientation.w = std::cos(yaw / 2);
  grid->data = {0, 10, 20,
    -1, 40, 100};
  return grid;
}
}  // namespace

TEST(Grid, ReadsEveryCell)
{
  const Grid grid{make_msg()};
  EXPECT_EQ(grid.occupancy_at({-0.75, -1.75}), 0);
  EXPECT_EQ(grid.occupancy_at({-0.25, -1.75}), 10);
  EXPECT_EQ(grid.occupancy_at({0.25, -1.75}), 20);
  EXPECT_EQ(grid.occupancy_at({-0.75, -1.25}), -1);  // unknown, not out of bounds
  EXPECT_EQ(grid.occupancy_at({-0.25, -1.25}), 40);
  EXPECT_EQ(grid.occupancy_at({0.25, -1.25}), 100);
}

TEST(Grid, LowerEdgesAreInsideAndUpperEdgesAreOutside)
{
  const Grid grid{make_msg()};
  EXPECT_EQ(grid.occupancy_at({-1.0, -2.0}), 0);
  EXPECT_EQ(grid.occupancy_at({0.5, -1.75}), std::nullopt);
  EXPECT_EQ(grid.occupancy_at({-0.75, -1.0}), std::nullopt);
  EXPECT_EQ(grid.occupancy_at({-1.01, -1.75}), std::nullopt);
}

TEST(Grid, HandlesRotatedOrigin)
{
  // Rotated by 90 degrees, columns advance along +y and rows along -x.
  const Grid grid{make_msg(M_PI / 2)};
  EXPECT_EQ(grid.occupancy_at({-1.25, -1.75}), 0);
  EXPECT_EQ(grid.occupancy_at({-1.25, -0.75}), 20);
  EXPECT_EQ(grid.occupancy_at({-1.75, -0.75}), 100);
  EXPECT_EQ(grid.occupancy_at({-0.75, -1.75}), std::nullopt);

  const auto bounds = grid.bounds();
  EXPECT_NEAR(bounds.min.x, -2.0, 1e-9);
  EXPECT_NEAR(bounds.max.x, -1.0, 1e-9);
  EXPECT_NEAR(bounds.min.y, -2.0, 1e-9);
  EXPECT_NEAR(bounds.max.y, -0.5, 1e-9);
}

TEST(Grid, RejectsNonFiniteAndHugeCoordinates)
{
  const Grid grid{make_msg()};
  EXPECT_EQ(grid.occupancy_at({std::numeric_limits<double>::quiet_NaN(), -1.75}), std::nullopt);
  EXPECT_EQ(grid.occupancy_at({-0.75, std::numeric_limits<double>::infinity()}), std::nullopt);
  EXPECT_EQ(grid.occupancy_at({1e300, -1.75}), std::nullopt);
}

TEST(Grid, OutsideIsUnknown)
{
  const Grid grid{make_msg()};
  EXPECT_EQ(grid.cell_at({-0.75, -1.75}), Grid::Cell::Free);
  EXPECT_EQ(grid.cell_at({0.25, -1.25}), Grid::Cell::Occupied);
  EXPECT_EQ(grid.cell_at({-0.75, -1.25}), Grid::Cell::Unknown);
  EXPECT_EQ(grid.cell_at({5.0, 5.0}), Grid::Cell::Unknown);
}

TEST(Grid, SingleUnknownCellsAreNotUnexplored)
{
  const auto grid = draw(
  {
    "........??",
    "........??",
    "..?.....??",
    "........??",
    "........??",
    });
  EXPECT_FALSE(grid.is_unexplored({2.5, 2.5}));
  EXPECT_TRUE(grid.is_unexplored({8.5, 2.5}));
  EXPECT_TRUE(grid.is_unexplored({-0.5, 2.5}));  // just outside
  EXPECT_FALSE(grid.is_unexplored({5.5, 2.5}));  // free
}

TEST(Grid, ChecksTheMessage)
{
  EXPECT_TRUE(is_valid(*make_msg()));

  auto msg = make_msg();
  msg->info.resolution = 0.0f;
  EXPECT_FALSE(is_valid(*msg));

  msg = make_msg();
  msg->data.pop_back();
  EXPECT_FALSE(is_valid(*msg));
  EXPECT_THROW(Grid{msg}, std::invalid_argument);
  EXPECT_THROW(Grid{nullptr}, std::invalid_argument);
}
