#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "grids.hpp"
#include "rrt_exploration/travel.hpp"

using rrt_exploration::Point2D;
using rrt_exploration::travel_distances;

TEST(Travel, StraightLineInFreeSpace)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({"........", "........"}), {}}};
  const auto d = travel_distances(maps, {0.5, 0.5}, {{7.5, 0.5}, {0.5, 0.5}});
  EXPECT_NEAR(d[0], 7.0, 1e-5);
  EXPECT_NEAR(d[1], 0.0, 1e-5);
}

TEST(Travel, GoesAroundWalls)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({
        ".........",
        ".........",
        "########.",
        "........."}), {}}};
  // From the bottom left corner to above the wall: 8 cells to the right and then back
  const auto d = travel_distances(maps, {0.5, 0.5}, {{0.5, 3.5}});
  EXPECT_GT(d[0], 15.0);
  EXPECT_LT(d[0], 19.0);
}

TEST(Travel, PlacesWithoutAWayAreFartherThanAllOthers)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({"..........#...#"}), {}}};
  const auto d = travel_distances(maps, {0.5, 0.5}, {{12.5, 0.5}, {9.5, 0.5}});
  EXPECT_GE(d[0], rrt_exploration::kNoKnownWay);
  EXPECT_TRUE(std::isfinite(d[0]));
  EXPECT_NEAR(d[1], 9.0, 1e-5);
}

TEST(Travel, UsesTheMapThatKnowsAWay)
{
  // The first robot has not seen the right half yet. The map of the second starts at x = 5.
  const std::vector<rrt_exploration::PlacedGrid> maps{
    {draw({"..........", "..........", ".........."}), {}},
    {draw({"###....", "......#", "......."}), {5.0, 0.0, 0.0}}};
  const auto d = travel_distances(maps, {6.5, 0.5}, {{11.5, 0.5}, {0.5, 0.5}});
  EXPECT_NEAR(d[0], 5.0, 1e-5);
  EXPECT_NEAR(d[1], 6.0, 1e-5);
}

TEST(Travel, ReachesFrontiersNextToAnObstacle)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({"......#..."}, 0.1f), {}}};
  EXPECT_LT(travel_distances(maps, {0.05, 0.05}, {{0.65, 0.05}})[0], 1.0);
}

TEST(Travel, LeavesACellNextToAnObstacle)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({"....", "#...", "#...", "...."}, 1.0f),
    {}}};
  EXPECT_LT(travel_distances(maps, {0.5, 1.5}, {{3.5, 1.5}}).front(), 5.0);
}

TEST(Travel, AcceptsPointsThatAreNotNumbers)
{
  const std::vector<rrt_exploration::PlacedGrid> maps{{draw({"...", "..."}), {}}};
  EXPECT_FALSE(travel_distances(maps, {0.5, 0.5}, {{std::nan(""), 0.5}})[0] < 100.0);
}
