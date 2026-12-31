#ifndef RRT_DETECTOR_HPP_
#define RRT_DETECTOR_HPP_

#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "markers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rrt_exploration/map.hpp"
#include "rrt_exploration/rrt.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rrt_exploration
{

// What the global and local detectors have in common: growing a tree on a map and publishing the
// frontiers it finds.
class RrtDetector : public rclcpp::Node
{
protected:
  RrtDetector(
    const std::string & name, const rclcpp::NodeOptions & options, const Color & tree_color);

  // Starts detecting frontiers on a map. The frame is the unique name of the map's frame.
  void start(const std::string & map_topic, const std::string & frame);

  // Where the tree starts, in the map's frame. Empty if that is not known yet.
  virtual std::vector<Point2D> roots() = 0;

  // Called after the tree found a frontier.
  virtual void on_frontier(Rrt &) {}

private:
  void grow(int branches);
  void publish_frontier(const Point2D & frontier);
  void publish_shapes();

  Rrt tree_;
  Color tree_color_;
  std::string frame_;
  std::optional<Map> map_;
  std::size_t map_version_{0};
  std::vector<Point2D> recent_frontiers_;  // Since the last time the shapes were published
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr frontier_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr shapes_pub_;
  rclcpp::TimerBase::SharedPtr grow_timer_;
  rclcpp::TimerBase::SharedPtr shapes_timer_;
};

}  // namespace rrt_exploration

#endif  // RRT_DETECTOR_HPP_
