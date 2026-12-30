#ifndef RRT_EXPLORATION__MAP_HPP_
#define RRT_EXPLORATION__MAP_HPP_

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rrt_exploration/grid.hpp"
#include "rrt_exploration/information_gain.hpp"
#include "rrt_exploration/robot.hpp"

namespace rrt_exploration
{

// The latest valid map received on a topic.
class Map
{
public:
  Map(rclcpp::Node & node, const std::string & topic);

  // Nullopt until the first map arrives.
  const std::optional<Grid> & grid() const {return grid_;}

  // Changes every time a new map arrives.
  std::size_t version() const {return version_;}

  // When the latest map arrived, in seconds. 0 before the first one.
  double received_at() const {return received_at_;}

private:
  RCLCPP_DISABLE_COPY(Map)

  std::optional<Grid> grid_;
  std::size_t version_{0};
  double received_at_{0.0};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
};

// The maps that each robot of a team publishes on the same topic of its namespace.
class TeamMap
{
public:
  // The team must outlive the map.
  TeamMap(rclcpp::Node & node, const Team & team, const std::string & topic);

  // The maps that were received and whose pose in the global frame is known.
  std::vector<PlacedGrid> grids() const;

  // When the latest map of a robot arrived, in seconds. 0 before the first one.
  double received_at(std::size_t robot) const {return maps_[robot]->received_at();}

private:
  const Team & team_;
  std::vector<std::unique_ptr<Map>> maps_;  // In the order of the team
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__MAP_HPP_
