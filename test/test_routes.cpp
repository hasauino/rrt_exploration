#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/routes.hpp"

using rrt_exploration::Point2D;
using rrt_exploration::RouteCosts;
using rrt_exploration::Routes;
using rrt_exploration::shortest_routes;

namespace
{
constexpr double kInfinity = std::numeric_limits<double>::infinity();

RouteCosts straight_lines(const std::vector<Point2D> & robots, const std::vector<Point2D> & stops)
{
  RouteCosts costs;
  for (const auto & robot : robots) {
    costs.from_robot.emplace_back();
    for (const auto & stop : stops) {
      costs.from_robot.back().push_back(distance(robot, stop));
    }
  }
  for (const auto & a : stops) {
    costs.between.emplace_back();
    for (const auto & b : stops) {
      costs.between.back().push_back(distance(a, b));
    }
  }
  return costs;
}

double length(const RouteCosts & costs, std::size_t robot, const std::vector<std::size_t> & route)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < route.size(); ++i) {
    sum += i == 0 ? costs.from_robot[robot][route[0]] : costs.between[route[i - 1]][route[i]];
    if (costs.from_robot[robot][route[i]] == kInfinity) {
      return kInfinity;
    }
  }
  return sum;
}

// The longest route and the sum of all of them
std::pair<double, double> score(const RouteCosts & costs, const Routes & routes)
{
  std::pair<double, double> result{0.0, 0.0};
  for (std::size_t r = 0; r < routes.size(); ++r) {
    const double l = length(costs, r, routes[r]);
    result = {std::max(result.first, l), result.second + l};
  }
  return result;
}

// Tries every order of the stops, cut into one piece per robot in every way
std::pair<double, double> best_score(const RouteCosts & costs, std::size_t stops)
{
  const std::size_t robots = costs.from_robot.size();
  std::vector<std::size_t> order(stops + robots - 1);  // Values from stops on are the cuts
  std::iota(order.begin(), order.end(), 0);
  std::pair<double, double> best{kInfinity, kInfinity};
  do {
    Routes routes(1);
    for (const auto i : order) {
      if (i >= stops) {
        routes.emplace_back();
      } else {
        routes.back().push_back(i);
      }
    }
    best = std::min(best, score(costs, routes));
  } while (std::next_permutation(order.begin(), order.end()));
  return best;
}

void expect_every_stop_once(const Routes & routes, std::size_t stops)
{
  std::vector<std::size_t> visited;
  for (const auto & route : routes) {
    visited.insert(visited.end(), route.begin(), route.end());
  }
  std::sort(visited.begin(), visited.end());
  std::vector<std::size_t> all(stops);
  std::iota(all.begin(), all.end(), 0);
  EXPECT_EQ(visited, all);
}

std::vector<Point2D> random_points(std::mt19937 & random, std::size_t count)
{
  std::uniform_real_distribution<double> position{0.0, 20.0};
  std::vector<Point2D> points;
  for (std::size_t i = 0; i < count; ++i) {
    const double x = position(random);
    points.push_back({x, position(random)});
  }
  return points;
}
}  // namespace

TEST(Routes, NothingToVisit)
{
  EXPECT_EQ(shortest_routes(straight_lines({{0.0, 0.0}, {1.0, 0.0}}, {})), Routes(2));
}

TEST(Routes, GoesToTheNearEndFirst)
{
  // The closest stop is in the middle: starting there would mean driving back
  const auto costs = straight_lines({{0.0, 0.0}}, {{3.0, 0.0}, {-1.0, 0.0}, {6.0, 0.0}});
  EXPECT_EQ(shortest_routes(costs), (Routes{{1, 0, 2}}));
}

TEST(Routes, OneRobotDrivesTheShortestRoute)
{
  std::mt19937 random{1};
  for (int i = 0; i < 50; ++i) {
    const std::size_t stops = 1 + i % 7;
    const auto costs = straight_lines(random_points(random, 1), random_points(random, stops));
    const auto routes = shortest_routes(costs);
    expect_every_stop_once(routes, stops);
    EXPECT_NEAR(score(costs, routes).first, best_score(costs, stops).first, 1e-9);
  }
}

TEST(Routes, SeveralRobotsFinishAsSoonAsPossible)
{
  std::mt19937 random{2};
  for (int i = 0; i < 40; ++i) {
    const std::size_t robots = 2 + i % 2;
    const std::size_t stops = 1 + i % 6;
    const auto costs = straight_lines(random_points(random, robots), random_points(random, stops));
    const auto routes = shortest_routes(costs);
    ASSERT_EQ(routes.size(), robots);
    expect_every_stop_once(routes, stops);
    const auto [longest, sum] = score(costs, routes);
    const auto [best_longest, best_sum] = best_score(costs, stops);
    EXPECT_NEAR(longest, best_longest, 1e-9);
    EXPECT_NEAR(sum, best_sum, 1e-9);
  }
}

TEST(Routes, OnlySendsRobotsWhereTheyMayGo)
{
  auto costs = straight_lines({{0.0, 0.0}, {9.0, 0.0}}, {{1.0, 0.0}, {8.0, 0.0}});
  costs.from_robot[0][0] = kInfinity;
  const auto routes = shortest_routes(costs);
  expect_every_stop_once(routes, 2);
  EXPECT_LT(score(costs, routes).first, kInfinity);
}

TEST(Routes, ManyStops)
{
  // On a line, so that the shortest route is known. The numbers of the stops are shuffled.
  std::vector<Point2D> line;
  for (int i = 0; i < 25; ++i) {
    line.push_back({1.0 + (i * 7) % 25, 0.0});
  }
  const auto one = straight_lines({{0.0, 0.0}}, line);
  const auto routes = shortest_routes(one);
  expect_every_stop_once(routes, line.size());
  EXPECT_NEAR(score(one, routes).first, 25.0, 1e-9);

  const auto two = straight_lines({{0.0, 0.0}, {26.0, 0.0}}, line);
  const auto shared = shortest_routes(two);
  expect_every_stop_once(shared, line.size());
  EXPECT_NEAR(score(two, shared).first, 13.0, 1e-9);
}

TEST(Routes, ManyStopsAreCloseToTheOptimum)
{
  // Two far apart groups that are each solved exactly, and together have more than 12 stops
  std::mt19937 random{3};
  for (int i = 0; i < 10; ++i) {
    const auto near = random_points(random, 8);
    auto stops = near;
    for (const auto & p : random_points(random, 8)) {
      stops.push_back({p.x + 1000.0, p.y});
    }
    const std::vector<Point2D> robots{{0.0, 0.0}, {1000.0, 0.0}};
    const auto costs = straight_lines(robots, stops);
    double best = 0.0;
    for (std::size_t r = 0; r < 2; ++r) {
      const auto part = straight_lines(
        {robots[r]}, {stops.begin() + 8 * r, stops.begin() + 8 * (r + 1)});
      best = std::max(best, score(part, shortest_routes(part)).first);
    }
    EXPECT_LT(score(costs, shortest_routes(costs)).first, 1.05 * best);
  }
}

TEST(Routes, TwelveStopsAndFourRobotsAreFastEnough)
{
  std::mt19937 random{4};
  const auto costs = straight_lines(random_points(random, 4), random_points(random, 12));
  const auto start = std::chrono::steady_clock::now();
  expect_every_stop_once(shortest_routes(costs), 12);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(500));
}
