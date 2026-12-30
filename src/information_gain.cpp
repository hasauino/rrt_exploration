#include "rrt_exploration/information_gain.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rrt_exploration
{

double unknown_area(const std::vector<PlacedGrid> & maps, const Point2D & center, double radius)
{
  return shared_unknown_area(maps, center, center, radius);
}

double shared_unknown_area(
  const std::vector<PlacedGrid> & maps, const Point2D & a, const Point2D & b, double radius)
{
  if (maps.empty() || distance(a, b) >= 2.0 * radius) {
    return 0.0;
  }
  const double cell = maps.front().grid.resolution();
  const int n = static_cast<int>(std::ceil(radius / cell));
  int count = 0;
  for (int i = -n; i <= n; ++i) {
    for (int j = -n; j <= n; ++j) {
      const Point2D p{a.x + i * cell, a.y + j * cell};
      if (distance(p, a) > radius || distance(p, b) > radius) {
        continue;
      }
      count += std::all_of(
        maps.begin(), maps.end(), [&p](const PlacedGrid & map) {
          return map.grid.cell_at(transform(map.grid_from_common, p)) == Grid::Cell::Unknown;
        });
    }
  }
  return count * cell * cell;
}

}  // namespace rrt_exploration
