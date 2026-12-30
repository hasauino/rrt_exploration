#include "rrt_exploration/grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rrt_exploration
{

namespace
{
constexpr int8_t kOccupied = 50;  // Cells above this are obstacles
constexpr int kWindow = 2;  // Cells to each side that is_unexplored() looks at
constexpr double kMinUnknownFraction = 0.4;  // The straight edge of an unknown area gives 0.6
}  // namespace

bool is_valid(const nav_msgs::msg::OccupancyGrid & grid)
{
  const auto & info = grid.info;
  return std::isfinite(info.resolution) && info.resolution > 0.0f && !grid.data.empty() &&
         grid.data.size() == static_cast<std::size_t>(info.width) * info.height;
}

Grid::Grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid)
: grid_{std::move(grid)}
{
  if (!grid_ || !is_valid(*grid_)) {
    throw std::invalid_argument("invalid occupancy grid");
  }
  const auto & origin = grid_->info.origin;
  origin_ = {origin.position.x, origin.position.y, tf2::getYaw(origin.orientation)};
  cos_yaw_ = std::cos(origin_.yaw);
  sin_yaw_ = std::sin(origin_.yaw);
}

std::optional<int8_t> Grid::occupancy_at(const Point2D & p) const
{
  const auto & info = grid_->info;
  const double dx = p.x - origin_.x;
  const double dy = p.y - origin_.y;
  const double col = std::floor((cos_yaw_ * dx + sin_yaw_ * dy) / info.resolution);
  const double row = std::floor((-sin_yaw_ * dx + cos_yaw_ * dy) / info.resolution);

  // Compared as doubles, before casting, so that NaN and huge values are rejected too.
  if (!(col >= 0 && col < info.width && row >= 0 && row < info.height)) {
    return std::nullopt;
  }
  return grid_->data[static_cast<std::size_t>(row) * info.width + static_cast<std::size_t>(col)];
}

Grid::Cell Grid::cell_at(const Point2D & p) const
{
  const auto value = occupancy_at(p);
  if (!value || *value < 0) {
    return Cell::Unknown;
  }
  return *value > kOccupied ? Cell::Occupied : Cell::Free;
}

bool Grid::is_unexplored(const Point2D & p) const
{
  if (cell_at(p) != Cell::Unknown) {
    return false;
  }
  int unknown = 0;
  for (int i = -kWindow; i <= kWindow; ++i) {
    for (int j = -kWindow; j <= kWindow; ++j) {
      unknown += cell_at({p.x + i * resolution(), p.y + j * resolution()}) == Cell::Unknown;
    }
  }
  constexpr int cells = (2 * kWindow + 1) * (2 * kWindow + 1);
  return unknown >= kMinUnknownFraction * cells;
}

Grid::Bounds Grid::bounds() const
{
  const double width = grid_->info.width * resolution();
  const double height = grid_->info.height * resolution();
  Bounds bounds{origin_.position(), origin_.position()};
  for (const auto & corner : {Point2D{width, 0.0}, Point2D{0.0, height}, Point2D{width, height}}) {
    const auto p = transform(origin_, corner);
    bounds.min = {std::min(bounds.min.x, p.x), std::min(bounds.min.y, p.y)};
    bounds.max = {std::max(bounds.max.x, p.x), std::max(bounds.max.y, p.y)};
  }
  return bounds;
}

}  // namespace rrt_exploration
