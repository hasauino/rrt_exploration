#ifndef GRIDS_HPP_
#define GRIDS_HPP_

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rrt_exploration/grid.hpp"

// Grid drawn with text: '.' is free, '#' is occupied and '?' is unknown. The first row is at the
// top, and the bottom left corner is the origin.
inline rrt_exploration::Grid draw(const std::vector<std::string> & rows, float resolution = 1.0f)
{
  auto msg = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  msg->info.resolution = resolution;
  msg->info.width = rows.front().size();
  msg->info.height = rows.size();
  msg->info.origin.orientation.w = 1.0;
  for (auto row = rows.rbegin(); row != rows.rend(); ++row) {
    for (const char c : *row) {
      msg->data.push_back(c == '#' ? 100 : c == '.' ? 0 : -1);
    }
  }
  return rrt_exploration::Grid{std::move(msg)};
}

#endif  // GRIDS_HPP_
