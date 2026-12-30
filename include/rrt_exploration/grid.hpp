#ifndef RRT_EXPLORATION__GRID_HPP_
#define RRT_EXPLORATION__GRID_HPP_

#include <cstdint>
#include <optional>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rrt_exploration/geometry.hpp"

namespace rrt_exploration
{

// True if the grid has a usable resolution and as many cells as its size says.
bool is_valid(const nav_msgs::msg::OccupancyGrid & grid);

// Read-only view of an occupancy grid. Points are in the grid's own frame.
class Grid
{
public:
  enum class Cell { Free, Occupied, Unknown };

  struct Bounds
  {
    Point2D min;
    Point2D max;
  };

  // Throws std::invalid_argument if the grid does not satisfy is_valid().
  explicit Grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);

  // 0-100 for a known cell, -1 for an unknown cell and nullopt if out of bounds.
  std::optional<int8_t> occupancy_at(const Point2D & p) const;

  // State of the cell. Everything outside the grid is unknown: SLAM crops the map to what was seen.
  Cell cell_at(const Point2D & p) const;

  // True if the cell is unknown and belongs to an unknown area. Single unknown cells between the
  // laser's rays are common in free space and are not worth exploring.
  bool is_unexplored(const Point2D & p) const;

  // Smallest box aligned with the frame's axes that contains the grid.
  Bounds bounds() const;

  double resolution() const {return grid_->info.resolution;}

  const nav_msgs::msg::OccupancyGrid & msg() const {return *grid_;}

private:
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  Pose2D origin_;
  double cos_yaw_;
  double sin_yaw_;
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__GRID_HPP_
