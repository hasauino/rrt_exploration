#ifndef RRT_EXPLORATION__DISCOVERY_HPP_
#define RRT_EXPLORATION__DISCOVERY_HPP_

#include <algorithm>
#include <optional>

namespace rrt_exploration
{

// Whether frontiers may be missing around a robot. What it discovers at its goal has to get into
// the map first, and then the detectors have to find the new frontiers.
class Discovery
{
public:
  // The time that the detectors need after a new map, and the longest time to wait, in seconds.
  explicit Discovery(double search_time, double timeout = 10.0)
  : search_time_{search_time}, timeout_{timeout} {}

  // To call regularly. Exploring is whether there is still a frontier at the goal of the robot, and
  // map_time is when the latest map arrived.
  void update(bool exploring, double map_time, double now)
  {
    if (exploring) {
      restart();
      return;
    }
    if (!explored_at_) {
      explored_at_ = now;
    }
    if (!map_at_ && map_time > *explored_at_) {
      map_at_ = map_time;
    }
  }

  // To call when the robot gets a new goal.
  void restart()
  {
    explored_at_.reset();
    map_at_.reset();
  }

  bool is_pending(double now) const
  {
    if (!explored_at_) {
      return false;
    }
    const double end = *explored_at_ + timeout_;
    return now < (map_at_ ? std::min(end, *map_at_ + search_time_) : end);
  }

private:
  double search_time_;
  double timeout_;
  std::optional<double> explored_at_;
  std::optional<double> map_at_;  // The first map after that
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__DISCOVERY_HPP_
