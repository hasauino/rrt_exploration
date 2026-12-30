#include "rrt_exploration/mean_shift.hpp"

#include <algorithm>
#include <cstddef>
#include <vector>

namespace rrt_exploration
{

namespace
{
constexpr int kMaxIterations = 300;
constexpr double kTolerance = 1e-3;  // Relative to the bandwidth

struct Cluster
{
  Point2D center;
  std::size_t size;
};
}  // namespace

std::vector<Point2D> mean_shift(const std::vector<Point2D> & points, double bandwidth)
{
  std::vector<Cluster> clusters;
  clusters.reserve(points.size());
  for (const auto & seed : points) {
    Cluster cluster{seed, 1};
    for (int i = 0; i < kMaxIterations; ++i) {
      Point2D sum;
      std::size_t size = 0;
      for (const auto & p : points) {
        if (distance(p, cluster.center) <= bandwidth) {
          sum.x += p.x;
          sum.y += p.y;
          ++size;
        }
      }
      if (size == 0) {
        break;
      }
      const Point2D mean{sum.x / size, sum.y / size};
      const double shift = distance(mean, cluster.center);
      cluster = {mean, size};
      if (shift <= kTolerance * bandwidth) {
        break;
      }
    }
    clusters.push_back(cluster);
  }

  // Many seeds end at the same center: keep the biggest cluster of each neighborhood.
  std::stable_sort(
    clusters.begin(), clusters.end(),
    [](const Cluster & a, const Cluster & b) {return a.size > b.size;});
  std::vector<Point2D> centers;
  for (const auto & cluster : clusters) {
    const bool is_new = std::none_of(
      centers.begin(), centers.end(),
      [&](const Point2D & c) {return distance(c, cluster.center) < bandwidth;});
    if (is_new) {
      centers.push_back(cluster.center);
    }
  }
  return centers;
}

}  // namespace rrt_exploration
