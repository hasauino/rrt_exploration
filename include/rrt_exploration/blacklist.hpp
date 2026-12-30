#ifndef RRT_EXPLORATION__BLACKLIST_HPP_
#define RRT_EXPLORATION__BLACKLIST_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

// Places a robot could not reach. Each one is avoided for a while, and for twice as long every
// time it fails again, so that an unreachable frontier does not keep exploration going forever.
class Blacklist
{
public:
  // Times are in seconds and distances in meters.
  Blacklist(double radius, double duration)
  : radius_{radius}, duration_{duration} {}

  void add(const Point2D & p, double now)
  {
    auto entry = std::find_if(
      entries_.begin(), entries_.end(),
      [&](const Entry & e) {return distance(e.position, p) <= radius_;});
    if (entry == entries_.end()) {
      entry = entries_.insert(entries_.end(), Entry{p, 0.0, 0});
    }
    entry->until = now + duration_ * std::pow(2.0, std::min(entry->failures, kMaxDoublings));
    ++entry->failures;
  }

  bool contains(const Point2D & p, double now) const
  {
    return std::any_of(
      entries_.begin(), entries_.end(),
      [&](const Entry & e) {return now < e.until && distance(e.position, p) <= radius_;});
  }

  // The places to avoid now.
  std::vector<Point2D> places(double now) const
  {
    std::vector<Point2D> places;
    for (const auto & e : entries_) {
      if (now < e.until) {
        places.push_back(e.position);
      }
    }
    return places;
  }

private:
  static constexpr int kMaxDoublings = 10;

  struct Entry
  {
    Point2D position;
    double until;
    int failures;
  };

  double radius_;
  double duration_;
  std::vector<Entry> entries_;
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__BLACKLIST_HPP_
