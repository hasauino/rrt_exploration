#include "rrt_exploration/assignment.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <vector>

namespace rrt_exploration
{

namespace
{

class Assigner
{
public:
  Assigner(
    const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
    const AssignmentQueries & queries, const AssignmentParams & params)
  : robots_{robots}, frontiers_{frontiers}, queries_{queries}, params_{params}
  {
    for (const auto & frontier : frontiers) {
      gains_.push_back(queries.gain(frontier));
    }
    for (const auto & robot : robots) {
      goals_.push_back(robot.goal);
    }
  }

  std::vector<Assignment> run()
  {
    std::vector<Assignment> result;
    while (const auto best = best_for_idle_robots()) {
      goals_[best->robot] = frontiers_[best->frontier];
      result.push_back(*best);
    }
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      if (!robots_[r].goal) {
        continue;
      }
      if (const auto better = better_than_current(r)) {
        goals_[r] = frontiers_[better->frontier];
        result.push_back(*better);
      }
    }
    return result;
  }

private:
  struct Candidate : Assignment
  {
    double revenue;
  };

  // Nullopt if there is too little to discover there for this robot.
  std::optional<double> revenue(std::size_t robot, const Point2D & target, double gain) const
  {
    for (std::size_t other = 0; other < goals_.size(); ++other) {
      if (other != robot && goals_[other]) {
        gain -= queries_.shared_gain(target, *goals_[other]);
      }
    }
    if (gain < params_.min_info_gain) {
      return std::nullopt;
    }
    const auto & position = robots_[robot].position;
    const auto & goal = robots_[robot].goal;
    if (distance(position, target) <= params_.hysteresis_radius ||
      (goal && distance(*goal, target) <= params_.hysteresis_radius))
    {
      gain *= params_.hysteresis_gain;
    }
    return gain * params_.info_multiplier - distance(position, target);
  }

  std::optional<Candidate> best_for(std::size_t robot) const
  {
    std::optional<Candidate> best;
    for (std::size_t f = 0; f < frontiers_.size(); ++f) {
      if (!queries_.allowed(robot, f)) {
        continue;
      }
      const auto value = revenue(robot, frontiers_[f], gains_[f]);
      if (value && (!best || *value > best->revenue)) {
        best = Candidate{{robot, f}, *value};
      }
    }
    return best;
  }

  std::optional<Candidate> best_for_idle_robots() const
  {
    std::optional<Candidate> best;
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      if (goals_[r]) {
        continue;
      }
      const auto candidate = best_for(r);
      if (candidate && (!best || candidate->revenue > best->revenue)) {
        best = candidate;
      }
    }
    return best;
  }

  std::optional<Candidate> better_than_current(std::size_t robot) const
  {
    const auto & goal = *robots_[robot].goal;
    const auto best = best_for(robot);
    if (!best || distance(frontiers_[best->frontier], goal) <= params_.min_goal_change) {
      return std::nullopt;
    }
    const auto current = revenue(robot, goal, queries_.gain(goal));
    if (current && best->revenue <= *current) {
      return std::nullopt;
    }
    return best;
  }

  const std::vector<RobotState> & robots_;
  const std::vector<Point2D> & frontiers_;
  const AssignmentQueries & queries_;
  const AssignmentParams & params_;
  std::vector<double> gains_;
  std::vector<std::optional<Point2D>> goals_;  // Includes the ones assigned so far
};

}  // namespace

std::vector<Assignment> assign(
  const std::vector<RobotState> & robots, const std::vector<Point2D> & frontiers,
  const AssignmentQueries & queries, const AssignmentParams & params)
{
  return Assigner{robots, frontiers, queries, params}.run();
}

}  // namespace rrt_exploration
