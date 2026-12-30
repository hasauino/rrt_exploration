#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "grids.hpp"
#include "rrt_exploration/information_gain.hpp"

using rrt_exploration::merge_regions;
using rrt_exploration::PlacedGrid;
using rrt_exploration::Point2D;
using rrt_exploration::shared_unknown_area;
using rrt_exploration::unexplored_area;
using rrt_exploration::unknown_area;

namespace
{
// 10 m x 10 m with cells of 0.1 m
rrt_exploration::Grid filled(char cell)
{
  return draw(std::vector<std::string>(100, std::string(100, cell)), 0.1f);
}
}  // namespace

TEST(InformationGain, IsAnAreaInSquareMeters)
{
  const std::vector<PlacedGrid> unknown{{filled('?'), {}}};
  EXPECT_NEAR(unknown_area(unknown, {5.0, 5.0}, 1.0), M_PI, 0.1);
  const std::vector<PlacedGrid> free{{filled('.'), {}}};
  EXPECT_EQ(unknown_area(free, {5.0, 5.0}, 1.0), 0.0);
  EXPECT_EQ(unknown_area({}, {5.0, 5.0}, 1.0), 0.0);
}

TEST(InformationGain, CountsWhatIsOutsideTheMap)
{
  const std::vector<PlacedGrid> free{{filled('.'), {}}};
  EXPECT_NEAR(unknown_area(free, {10.0, 5.0}, 1.0), M_PI / 2, 0.15);
}

TEST(InformationGain, WhatOneRobotKnowsIsKnown)
{
  // The second map covers x from 5 to 15 of the common frame. It is also turned around.
  const std::vector<PlacedGrid> maps{{filled('?'), {}}, {filled('.'), {15.0, 10.0, M_PI}}};
  EXPECT_NEAR(unknown_area(maps, {3.0, 5.0}, 1.0), M_PI, 0.1);
  EXPECT_EQ(unknown_area(maps, {7.0, 5.0}, 1.0), 0.0);
  EXPECT_NEAR(unknown_area(maps, {5.0, 5.0}, 1.0), M_PI / 2, 0.15);
}

TEST(InformationGain, SharedAreaShrinksWithDistance)
{
  const std::vector<PlacedGrid> unknown{{filled('?'), {}}};
  EXPECT_NEAR(shared_unknown_area(unknown, {5.0, 5.0}, {5.0, 5.0}, 1.0), M_PI, 0.1);
  // Two circles of radius 1 whose centers are 1 m apart
  EXPECT_NEAR(shared_unknown_area(unknown, {5.0, 5.0}, {6.0, 5.0}, 1.0), 1.228, 0.1);
  EXPECT_EQ(shared_unknown_area(unknown, {5.0, 5.0}, {7.0, 5.0}, 1.0), 0.0);
}

TEST(InformationGain, GapsBetweenRaysAreExplored)
{
  std::vector<std::string> rows(100, std::string(100, '.'));
  for (std::size_t r = 0; r < rows.size(); r += 5) {
    rows[r] = std::string(100, '?');
  }
  const std::vector<PlacedGrid> striped{{draw(rows, 0.1f), {}}};
  EXPECT_GT(unknown_area(striped, {5.0, 5.0}, 1.0), 0.5);
  EXPECT_EQ(unexplored_area(striped, {5.0, 5.0}, 1.0), 0.0);

  const std::vector<PlacedGrid> unknown{{filled('?'), {}}};
  EXPECT_NEAR(unexplored_area(unknown, {5.0, 5.0}, 1.0), M_PI, 0.1);
}

TEST(MergeRegions, KeepsTheFirstPointOfEachRegion)
{
  const std::vector<PlacedGrid> maps{{filled('.'), {}}};
  const auto points = merge_regions({{2.0, 2.0}, {3.0, 2.0}, {4.2, 2.0}, {2.0, 3.0}}, maps, 1.5);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_EQ(points[0].x, 2.0);
  EXPECT_EQ(points[0].y, 2.0);
  EXPECT_EQ(points[1].x, 4.2);
}

TEST(MergeRegions, KeepsBothSidesOfAWall)
{
  std::vector<std::string> rows(100, std::string(100, '.'));
  for (auto & row : rows) {
    row[50] = '#';
  }
  const std::vector<PlacedGrid> maps{{draw(rows, 0.1f), {}}};
  EXPECT_EQ(merge_regions({{4.7, 5.0}, {5.4, 5.0}}, maps, 1.5).size(), 2u);
  EXPECT_EQ(merge_regions({{4.7, 5.0}, {4.0, 5.0}}, maps, 1.5).size(), 1u);
}
