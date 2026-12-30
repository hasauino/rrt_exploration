#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "rrt_exploration/assignment.hpp"

using rrt_exploration::assign;
using rrt_exploration::AssignmentParams;
using rrt_exploration::AssignmentQueries;
using rrt_exploration::Point2D;

namespace
{
// Every place has the same gain, and gains overlap completely within 1 m.
const AssignmentQueries kSameGain{
  [](const Point2D &) {return 1.0;},
  [](const Point2D & a, const Point2D & b) {return distance(a, b) < 1.0 ? 1.0 : 0.0;},
  [](std::size_t, std::size_t) {return true;}};
}  // namespace

TEST(Assignment, NothingToAssign)
{
  EXPECT_TRUE(assign({}, {{1.0, 0.0}}, kSameGain, {}).empty());
  EXPECT_TRUE(assign({{{0.0, 0.0}, {}}}, {}, kSameGain, {}).empty());
}

TEST(Assignment, PrefersTheCloserFrontier)
{
  const auto result = assign({{{0.0, 0.0}, {}}}, {{9.0, 0.0}, {5.0, 0.0}}, kSameGain, {});
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].frontier, 1u);
}

TEST(Assignment, PrefersMoreInformation)
{
  auto queries = kSameGain;
  queries.gain = [](const Point2D & p) {return p.x > 8.0 ? 3.0 : 1.0;};
  const auto result = assign({{{0.0, 0.0}, {}}}, {{9.0, 0.0}, {5.0, 0.0}}, queries, {});
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].frontier, 0u);
}

TEST(Assignment, RobotsGetDifferentFrontiers)
{
  // Both robots are closest to the first frontier, and the second one is right next to it.
  const auto result = assign(
    {{{0.0, 0.0}, {}}, {{0.0, 1.0}, {}}}, {{4.0, 0.0}, {4.5, 0.0}, {-9.0, 0.0}}, kSameGain, {});
  ASSERT_EQ(result.size(), 2u);
  EXPECT_NE(result[0].robot, result[1].robot);
  EXPECT_EQ(result[0].frontier, 0u);
  EXPECT_EQ(result[1].frontier, 2u);
}

TEST(Assignment, ARobotStaysIdleIfTheOthersDiscoverEverything)
{
  const auto result = assign(
    {{{0.0, 0.0}, {}}, {{0.0, 1.0}, {}}}, {{4.0, 0.0}}, kSameGain, {});
  EXPECT_EQ(result.size(), 1u);
}

TEST(Assignment, RespectsWhatIsNotAllowed)
{
  auto queries = kSameGain;
  queries.allowed = [](std::size_t, std::size_t frontier) {return frontier != 1;};
  const auto result = assign({{{0.0, 0.0}, {}}}, {{9.0, 0.0}, {5.0, 0.0}}, queries, {});
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].frontier, 0u);
}

TEST(Assignment, BusyRobotsKeepTheirGoal)
{
  // The other frontier is a bit closer, but the current goal is preferred
  EXPECT_TRUE(
    assign({{{0.0, 0.0}, Point2D{6.0, 0.0}}}, {{6.0, 0.0}, {-5.5, 0.0}}, kSameGain, {}).empty());
  // The frontier only moved a little
  EXPECT_TRUE(assign({{{0.0, 0.0}, Point2D{6.0, 0.0}}}, {{5.7, 0.0}}, kSameGain, {}).empty());
}

TEST(Assignment, BusyRobotsSwitchWhenTheirGoalWasDiscovered)
{
  auto queries = kSameGain;
  queries.gain = [](const Point2D & p) {return p.x > 0.0 ? 0.0 : 1.0;};
  const auto result = assign({{{0.0, 0.0}, Point2D{6.0, 0.0}}}, {{-9.0, 0.0}}, queries, {});
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].frontier, 0u);
}
