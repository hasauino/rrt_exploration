#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "markers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_exploration/map.hpp"
#include "rrt_exploration/opencv_frontiers.hpp"

namespace rrt_exploration
{

// Finds all the frontiers of a map with image processing.
class OpencvDetector : public rclcpp::Node
{
public:
  explicit OpencvDetector(const rclcpp::NodeOptions & options)
  : Node{"opencv_detector", options},
    frame_{declare_parameter("frame", "map")},
    map_{*this, "map"}
  {
    frontier_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("detected_points", 100);
    shapes_pub_ = create_publisher<Marker>("~/shapes", 10);
    const double rate = declare_parameter("rate", 1.0);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {detect();});
  }

private:
  using Marker = visualization_msgs::msg::Marker;

  void detect()
  {
    if (!map_.grid()) {
      return;
    }
    auto shapes = std::make_unique<Marker>(
      make_marker(frame_, "detected_points", Marker::POINTS, 0.15, {1.0f, 0.0f, 0.0f}));
    for (const auto & frontier : find_frontiers(*map_.grid())) {
      auto msg = std::make_unique<geometry_msgs::msg::PointStamped>();
      msg->header.stamp = now();
      msg->header.frame_id = frame_;
      msg->point = to_msg(frontier);
      shapes->points.push_back(msg->point);
      frontier_pub_->publish(std::move(msg));
    }
    shapes_pub_->publish(std::move(shapes));
  }

  std::string frame_;
  Map map_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr frontier_pub_;
  rclcpp::Publisher<Marker>::SharedPtr shapes_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::OpencvDetector)
