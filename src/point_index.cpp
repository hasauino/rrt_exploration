#include "rrt_exploration/point_index.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>

namespace rrt_exploration
{

namespace
{
constexpr double kSquare = 0.5;  // Length of a side, in meters
constexpr std::size_t kFewPoints = 100;  // It is faster to look at all of them
}  // namespace

PointIndex::PointIndex(const Point2D & min, const Point2D & max)
: min_{min},
  columns_{static_cast<int>((max.x - min.x) / kSquare) + 1},
  rows_{static_cast<int>((max.y - min.y) / kSquare) + 1}
{
}

void PointIndex::add(const Point2D & p)
{
  points_.push_back(p);
  if (!squares_.empty()) {
    put_in_square(points_.size() - 1);
  } else if (points_.size() > kFewPoints) {
    squares_.resize(static_cast<std::size_t>(columns_) * rows_);
    for (std::size_t i = 0; i < points_.size(); ++i) {
      put_in_square(i);
    }
  }
}

std::size_t PointIndex::nearest(const Point2D & p) const
{
  std::size_t best = 0;
  double shortest = std::numeric_limits<double>::infinity();  // Squared
  const auto look_at = [&](std::size_t i) {
      const double dx = points_[i].x - p.x;
      const double dy = points_[i].y - p.y;
      const double squared = dx * dx + dy * dy;
      if (squared < shortest || (squared == shortest && i < best)) {
        shortest = squared;
        best = i;
      }
    };
  if (squares_.empty()) {
    for (std::size_t i = 0; i < points_.size(); ++i) {
      look_at(i);
    }
    return best;
  }

  // Rings of squares around the point, until the next ring is too far away to have a closer one
  const int center_column = column(p.x);
  const int center_row = row(p.y);
  for (int ring = 0; ring < std::max(columns_, rows_); ++ring) {
    const double gap = std::max(0, ring - 1) * kSquare;
    if (gap * gap > shortest) {
      break;
    }
    const int last_row = std::min(rows_ - 1, center_row + ring);
    for (int r = std::max(0, center_row - ring); r <= last_row; ++r) {
      const bool is_whole_row = ring == 0 || r == center_row - ring || r == center_row + ring;
      const int step = is_whole_row ? 1 : 2 * ring;
      for (int c = center_column - ring; c <= center_column + ring; c += step) {
        if (c >= 0 && c < columns_) {
          const auto & square = squares_[static_cast<std::size_t>(r) * columns_ + c];
          std::for_each(square.begin(), square.end(), look_at);
        }
      }
    }
  }
  return best;
}

void PointIndex::put_in_square(std::size_t point)
{
  const auto & p = points_[point];
  squares_[static_cast<std::size_t>(row(p.y)) * columns_ + column(p.x)].push_back(point);
}

// Points that are outside belong to the squares on the edge.
int PointIndex::column(double x) const
{
  return static_cast<int>(std::clamp((x - min_.x) / kSquare, 0.0, columns_ - 1.0));
}

int PointIndex::row(double y) const
{
  return static_cast<int>(std::clamp((y - min_.y) / kSquare, 0.0, rows_ - 1.0));
}

}  // namespace rrt_exploration
