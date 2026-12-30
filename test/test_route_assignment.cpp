// What the robots should do in situations that are drawn as text.

#include <gtest/gtest.h>

#include <cctype>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "grids.hpp"
#include "rrt_exploration/discovery.hpp"
#include "rrt_exploration/information_gain.hpp"
#include "rrt_exploration/route_assignment.hpp"
#include "rrt_exploration/travel.hpp"

using rrt_exploration::Discovery;
using rrt_exploration::PlacedGrid;
using rrt_exploration::Point2D;
using rrt_exploration::RobotState;

namespace
{
constexpr int kScale = 5;  // Cells of the map per character, in each direction
constexpr float kResolution = 0.1f;

// Each character is 0.5 m wide. Digits are robots and lower case letters are places, all in free
// space. As in the tests of the grid, '#' is occupied and '?' is unknown.
class Scenario
{
public:
  explicit Scenario(const std::vector<std::string> & drawing)
  {
    std::vector<std::string> rows;
    for (std::size_t r = 0; r < drawing.size(); ++r) {
      std::string row;
      for (std::size_t c = 0; c < drawing[r].size(); ++c) {
        const char symbol = drawing[r][c];
        const bool is_place = std::isalnum(static_cast<unsigned char>(symbol));
        if (is_place) {
          places_[symbol] = {
            (c + 0.5) * kScale * kResolution, (drawing.size() - r - 0.5) * kScale * kResolution};
        }
        row += std::string(kScale, is_place ? '.' : symbol);
      }
      rows.insert(rows.end(), kScale, row);
    }
    maps_.emplace_back(draw(rows, kResolution), rrt_exploration::Pose2D{});
  }

  // Where each robot drives to: "ab" if robot 1 goes to a and robot 2 to b, and '-' for nowhere.
  // The goals that the robots already have are given in the same way.
  std::string goals(
    const std::string & current, const std::string & frontiers, bool discovering = false) const
  {
    std::string result;
    for (const auto & goal : plan(current, frontiers, discovering).goals) {
      result += goal ? name(*goal) : '-';
    }
    return result;
  }

  // The whole route of the first robot.
  std::string route(const std::string & current, const std::string & frontiers) const
  {
    std::string result;
    const auto robots = plan(current, frontiers, false).routes;
    for (const auto & stop : robots.front()) {
      result += name(stop);
    }
    return result;
  }

private:
  rrt_exploration::RoutePlan plan(
    const std::string & current, const std::string & frontiers, bool discovering) const
  {
    std::vector<RobotState> robots;
    for (std::size_t i = 0; i < current.size(); ++i) {
      robots.push_back({places_.at(static_cast<char>('1' + i)), std::nullopt, discovering});
      if (current[i] != '-') {
        robots.back().goal = places_.at(current[i]);
      }
    }
    std::vector<Point2D> points;
    for (const char c : frontiers) {
      points.push_back(places_.at(c));
    }
    const rrt_exploration::RouteQueries queries{
      [this](const Point2D & p) {return unexplored_area(maps_, p, 1.0);},
      [](std::size_t, std::size_t) {return true;},
      [this](const Point2D & from, const std::vector<Point2D> & to) {
        return travel_distances(maps_, from, to);
      }};
    return plan_routes(robots, points, queries, {});
  }

  char name(const Point2D & p) const
  {
    for (const auto & [symbol, place] : places_) {
      if (distance(p, place) < 1e-6) {
        return symbol;
      }
    }
    return '!';
  }

  std::vector<PlacedGrid> maps_;
  std::map<char, Point2D> places_;
};
}  // namespace

TEST(OneRobot, DoesNotTakeTheOtherSideOfAWallForNearby)
{
  const Scenario s{{
    "#####################",
    "#.................???",
    "#1................b??",
    "#.................???",
    "################...##",
    "??................###",
    "??a...............###",
    "??................###",
    "#####################"}};
  EXPECT_EQ(s.route("-", "ab"), "ba");
}

TEST(OneRobot, VisitsTheRoomNextToItBeforeItCrossesTheHouse)
{
  // There is more to discover at b, but coming back for a would take longer
  const Scenario s{{
    "????##########################",
    "????..........................",
    "????b.......................1.",
    "????..........................",
    "????#################..#######",
    "????????????????????#..a??####",
    "????????????????????#...??####",
    "????????????????????##########"}};
  EXPECT_EQ(s.route("-", "ab"), "ab");
}

TEST(OneRobot, FinishesTheRoomBeforeItLeaves)
{
  const Scenario s{{
    "?????????????????????",
    "?????????????????????",
    "..........b..........",
    ".....................",
    "#######..############",
    "#.............#??????",
    "#....1........#??????",
    "#.............#??????",
    "#??a..........#??????",
    "#???..........#??????",
    "###############??????"}};
  EXPECT_EQ(s.route("-", "ab"), "ab");
  EXPECT_EQ(s.goals("a", "ab"), "a");
}

TEST(OneRobot, VisitsWhatItPassesOnTheWayToItsGoal)
{
  const Scenario s{{
    "##############################",
    "#...........................??",
    "#...1.......................b?",
    "#...........................??",
    "####..########################",
    "####a.########################",
    "###???########################",
    "###???########################"}};
  EXPECT_EQ(s.goals("b", "ab"), "a");
}

TEST(OneRobot, KeepsItsGoalIfTheOtherDirectionIsNotShorter)
{
  const Scenario s{{
    "###################",
    "??...............??",
    "??a......1......b??",
    "??...............??",
    "###################"}};
  EXPECT_EQ(s.goals("a", "ab"), "a");
  EXPECT_EQ(s.goals("b", "ab"), "b");
}

TEST(OneRobot, LeavesAGoalThatWasExploredOnTheWay)
{
  const Scenario s{{
    "##################",
    "#...............??",
    "#.x.....1......b??",
    "#...............??",
    "##################"}};
  EXPECT_EQ(s.goals("x", "b"), "b");
}

TEST(OneRobot, IgnoresWhatIsNotWorthAVisit)
{
  const Scenario s{{
    "##################",
    "#...............??",
    "#.x.....1......b??",
    "#...............??",
    "##################"}};
  EXPECT_EQ(s.route("-", "xb"), "b");
  EXPECT_EQ(s.goals("-", "x"), "-");
}

TEST(TwoRobots, EachTakesTheRegionsOnItsSide)
{
  const Scenario s{{
    "########################",
    "??....................??",
    "??a....1.......2.....b??",
    "??....................??",
    "########################"}};
  EXPECT_EQ(s.goals("--", "ab"), "ab");
}

TEST(TwoRobots, LeaveARegionToTheRobotThatIsAlreadyGoingThere)
{
  const Scenario s{{
    "##########################",
    "??......................??",
    "??c.................1...a?",
    "??......................??",
    "??.............2........??",
    "??......................??",
    "??......................b?",
    "??......................??",
    "##########################"}};
  EXPECT_EQ(s.goals("a-", "abc"), "ac");
  EXPECT_EQ(s.goals("--", "abc").find('c'), 1u);
}

TEST(TwoRobots, HelpIfNoOtherRegionIsLeft)
{
  const Scenario s{{
    "##########################",
    "#.......................??",
    "#...................1...a?",
    "#.......................??",
    "#..................2....??",
    "#.......................??",
    "#.......................b?",
    "#.......................??",
    "##########################"}};
  EXPECT_EQ(s.goals("a-", "ab"), "ab");
}

TEST(TwoRobots, OneStopsIfTheOtherIsCloserToTheLastRegion)
{
  const Scenario s{{
    "########################",
    "#.....................??",
    "#..1..............2..a??",
    "#.....................??",
    "########################"}};
  EXPECT_EQ(s.goals("a-", "a"), "-a");
}

TEST(TwoRobots, LeaveWhatHasNoKnownWayForLast)
{
  const Scenario s{{
    "########################",
    "#.................######",
    "#..1..........2...#??a.#",
    "#.................#??..#",
    "##......################",
    "##..b...################",
    "##?????#################"}};
  EXPECT_EQ(s.goals("--", "ab"), "b-");
  EXPECT_EQ(s.goals("--", "a"), "-a");
}

// What a robot discovers is not known immediately. These are the moments after robot 1 explored x:
// c is right behind it, but only the far b is known at first.
class Delay : public testing::Test
{
protected:
  const Scenario behind_x_{{
    "################################",
    "??.............................#",
    "??b.......................1.x..#",
    "??.............................#",
    "############################..##",
    "#########################????c.#",
    "#########################?????##"}};
  Discovery discovery_{1.0, 10.0};  // The detectors need 1 s after a new map

  std::string decide(
    const std::string & goal, const std::string & frontiers, double map_time, double now)
  {
    discovery_.update(false, map_time, now);
    return behind_x_.goals(goal, frontiers, discovery_.is_pending(now));
  }
};

TEST_F(Delay, DoesNotLeaveBeforeTheNewFrontiersAreKnown)
{
  EXPECT_EQ(decide("-", "b", 98.0, 100.0), "-");  // Reached x, but the map is older than that
  EXPECT_EQ(decide("-", "b", 98.0, 102.0), "-");
  EXPECT_EQ(decide("-", "b", 103.0, 103.0), "-");  // There is a new map, but no time to search it
  EXPECT_EQ(decide("-", "bc", 103.0, 103.5), "c");
}

TEST_F(Delay, KeepsDrivingToAGoalThatWasExploredOnTheWay)
{
  EXPECT_EQ(decide("x", "b", 98.0, 100.0), "x");
  EXPECT_EQ(decide("x", "bc", 103.0, 103.5), "c");
}

TEST_F(Delay, LeavesAsSoonAsNothingWasFoundInTheNewMap)
{
  EXPECT_EQ(decide("-", "b", 98.0, 100.0), "-");
  EXPECT_EQ(decide("-", "b", 103.0, 104.0), "b");
}

TEST_F(Delay, DoesNotWaitForeverForAMap)
{
  EXPECT_EQ(decide("-", "b", 98.0, 100.0), "-");
  EXPECT_EQ(decide("-", "b", 98.0, 110.0), "b");
}

TEST_F(Delay, WaitsAgainAfterEveryGoal)
{
  EXPECT_EQ(decide("-", "b", 98.0, 100.0), "-");
  EXPECT_EQ(decide("-", "b", 103.0, 104.0), "b");
  discovery_.restart();  // It got a new goal, and that was explored before the next decision
  EXPECT_EQ(decide("-", "b", 103.0, 105.0), "-");
}
