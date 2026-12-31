#include "rrt_exploration/route_assignment.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "rrt_exploration/routes.hpp"
#include "rrt_exploration/travel.hpp"

namespace rrt_exploration
{

namespace
{
// Of two routes with the same length, up to this, the robot stays on the one that it is on. In
// meters.
constexpr double kTie = 0.1;

class RoutePlanner
{
public:
  RoutePlanner(
    const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
    const RouteQueries & queries, const RouteParams & params)
  : robots_{robots}, queries_{queries}, params_{params}
  {
    add_stops(frontiers);
    leave_unknown_ways_for_last();
  }

  RoutePlan run() const
  {
    RoutePlan plan;
    plan.routes.resize(robots_.size());
    if (!stops_.empty() && !robots_.empty()) {
      const auto routes = shortest_routes(costs(), known_routes());
      for (std::size_t r = 0; r < robots_.size(); ++r) {
        for (const auto stop : routes[r]) {
          plan.routes[r].push_back(stops_[stop]);
        }
      }
    }
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      plan.goals.push_back(next_goal(robots_[r], plan.routes[r]));
    }
    return plan;
  }

private:
  // The frontiers that are worth a visit and that a robot may go to.
  void add_stops(const std::vector<Point2D> & frontiers)
  {
    from_robot_.resize(robots_.size());
    std::vector<std::vector<bool>> allowed(robots_.size());
    for (std::size_t f = 0; f < frontiers.size(); ++f) {
      std::vector<bool> may_go;
      for (std::size_t r = 0; r < robots_.size(); ++r) {
        may_go.push_back(queries_.allowed(r, f));
      }
      if (std::find(may_go.begin(), may_go.end(), true) == may_go.end() ||
        queries_.gain(frontiers[f]) < params_.min_info_gain)
      {
        continue;
      }
      stops_.push_back(frontiers[f]);
      for (std::size_t r = 0; r < robots_.size(); ++r) {
        allowed[r].push_back(may_go[r]);
      }
    }
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      from_robot_[r] = queries_.travel(robots_[r].position, stops_);
      for (std::size_t s = 0; s < stops_.size(); ++s) {
        if (!allowed[r][s]) {
          from_robot_[r][s] = std::numeric_limits<double>::infinity();
        }
      }
    }
  }

  // Without this, a robot would be sent there while others visit the rest.
  void leave_unknown_ways_for_last()
  {
    std::vector<std::size_t> known;
    for (std::size_t s = 0; s < stops_.size(); ++s) {
      const bool is_known = std::any_of(
        from_robot_.begin(), from_robot_.end(),
        [s](const auto & distances) {return distances[s] < kNoKnownWay;});
      if (is_known) {
        known.push_back(s);
      }
    }
    if (known.empty() || known.size() == stops_.size()) {
      return;
    }
    const auto keep = [&known](auto & values) {
        for (std::size_t i = 0; i < known.size(); ++i) {
          values[i] = values[known[i]];
        }
        values.resize(known.size());
      };
    keep(stops_);
    std::for_each(from_robot_.begin(), from_robot_.end(), keep);
  }

  RouteCosts costs() const
  {
    RouteCosts costs{from_robot_, {}};
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      if (const auto stop = current_stop(robots_[r])) {
        auto & cost = costs.from_robot[r][*stop];
        cost = std::max(0.0, cost - kTie);
      }
    }
    // The way back is as long, so half of the searches is enough
    costs.between.assign(stops_.size(), std::vector<double>(stops_.size(), 0.0));
    for (std::size_t a = 0; a + 1 < stops_.size(); ++a) {
      const auto distances =
        queries_.travel(stops_[a], {stops_.begin() + a + 1, stops_.end()});
      for (std::size_t i = 0; i < distances.size(); ++i) {
        const std::size_t b = a + 1 + i;
        costs.between[a][b] = costs.between[b][a] = distances[i];
      }
    }
    return costs;
  }

  // The routes that the robots already follow, without the stops that are done. Many stops can have
  // several routes of almost the same length. Without this, a robot could turn around every time
  // that another one of them is found.
  Routes known_routes() const
  {
    Routes routes(robots_.size());
    std::vector<bool> is_used(stops_.size(), false);
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      for (const auto & point : robots_[r].route) {
        const auto stop = stop_at(point);
        if (stop && !is_used[*stop] && std::isfinite(from_robot_[r][*stop])) {
          is_used[*stop] = true;
          routes[r].push_back(*stop);
        }
      }
    }
    return routes;
  }

  // The stop that is at the goal of the robot.
  std::optional<std::size_t> current_stop(const RobotState & robot) const
  {
    return robot.goal ? stop_at(*robot.goal) : std::nullopt;
  }

  // The closest stop, if it is close enough to be the same one.
  std::optional<std::size_t> stop_at(const Point2D & point) const
  {
    const auto closest = std::min_element(
      stops_.begin(), stops_.end(), [&point](const Point2D & a, const Point2D & b) {
        return distance(a, point) < distance(b, point);
      });
    if (closest == stops_.end() || distance(*closest, point) > params_.min_goal_change) {
      return std::nullopt;
    }
    return closest - stops_.begin();
  }

  std::optional<Point2D> next_goal(
    const RobotState & robot, const std::vector<Point2D> & route) const
  {
    if (route.empty()) {
      return robot.discovering ? robot.goal : std::nullopt;
    }
    const auto & next = route.front();
    if (robot.goal && distance(*robot.goal, next) <= params_.min_goal_change) {
      return robot.goal;
    }
    if (robot.discovering && !is_in_vicinity(robot, next)) {
      return robot.goal;
    }
    return next;
  }

  bool is_in_vicinity(const RobotState & robot, const Point2D & point) const
  {
    return queries_.travel(robot.position, {point}).front() <= params_.vicinity ||
           (robot.goal && queries_.travel(*robot.goal, {point}).front() <= params_.vicinity);
  }

  const std::vector<RobotState> & robots_;
  const RouteQueries & queries_;
  const RouteParams & params_;
  std::vector<Point2D> stops_;
  std::vector<std::vector<double>> from_robot_;  // To each stop. Infinite if it may not go there
};
}  // namespace

RoutePlan plan_routes(
  const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
  const RouteQueries & queries, const RouteParams & params)
{
  return RoutePlanner{robots, frontiers, queries, params}.run();
}

}  // namespace rrt_exploration
