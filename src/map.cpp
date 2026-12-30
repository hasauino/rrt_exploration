#include "rrt_exploration/map.hpp"

#include <memory>
#include <string>
#include <vector>

namespace rrt_exploration
{

Map::Map(rclcpp::Node & node, const std::string & topic)
{
  sub_ = node.create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic, rclcpp::QoS(1).transient_local(),
    [this, logger = node.get_logger(), clock = node.get_clock(), topic](
      nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
      if (!is_valid(*msg)) {
        RCLCPP_ERROR(
          logger, "Ignoring an invalid map on %s: %u x %u cells, resolution %f, data size %zu",
          topic.c_str(), msg->info.width, msg->info.height, msg->info.resolution,
          msg->data.size());
        return;
      }
      grid_.emplace(msg);
      ++version_;
      received_at_ = clock->now().seconds();
    });
}

TeamMap::TeamMap(rclcpp::Node & node, const Team & team, const std::string & topic)
: team_{team}
{
  for (const auto & robot : team) {
    maps_.push_back(std::make_unique<Map>(node, robot->topic(topic)));
  }
}

std::vector<PlacedGrid> TeamMap::grids() const
{
  std::vector<PlacedGrid> grids;
  for (std::size_t i = 0; i < maps_.size(); ++i) {
    const auto pose = team_[i]->map_pose();
    if (maps_[i]->grid() && pose) {
      grids.emplace_back(*maps_[i]->grid(), *pose);
    }
  }
  return grids;
}

}  // namespace rrt_exploration
