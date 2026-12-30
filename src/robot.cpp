#include "rrt_exploration/robot.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tf2/exceptions.hpp"
#include "tf2_ros/qos.hpp"

namespace rrt_exploration
{

Robot::Robot(rclcpp::Node & node, const Frames & frames, const std::string & name)
: name_{name}, frames_{frames}
{
  if (name_.empty()) {
    return;
  }
  // tf2_ros::TransformListener can only listen to one topic per node.
  own_buffer_.emplace(node.get_clock());
  const auto add = [this, logger = node.get_logger()](
    const tf2_msgs::msg::TFMessage & msg, bool is_static) {
      for (const auto & transform : msg.transforms) {
        try {
          own_buffer_->setTransform(transform, name_, is_static);
        } catch (const tf2::TransformException & e) {
          RCLCPP_ERROR(logger, "Ignoring a transform of %s: %s", name_.c_str(), e.what());
        }
      }
    };
  tf_sub_ = node.create_subscription<tf2_msgs::msg::TFMessage>(
    topic("tf"), tf2_ros::DynamicListenerQoS(),
    [add](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {add(*msg, false);});
  tf_static_sub_ = node.create_subscription<tf2_msgs::msg::TFMessage>(
    topic("tf_static"), tf2_ros::StaticListenerQoS(),
    [add](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {add(*msg, true);});
}

std::string Robot::topic(const std::string & topic) const
{
  return name_.empty() ? topic : name_ + "/" + topic;
}

std::string Robot::map_frame() const
{
  return name_.empty() ? frames_.map_frame() : name_ + "/" + frames_.map_frame();
}

std::optional<Pose2D> Robot::pose_in_map() const
{
  return lookup(
    own_buffer_ ? *own_buffer_ : frames_.buffer(), frames_.map_frame(), frames_.base_frame());
}

std::optional<Pose2D> Robot::map_pose() const
{
  return frames_.global_from(map_frame());
}

std::optional<Pose2D> Robot::pose() const
{
  const auto in_map = pose_in_map();
  const auto map = map_pose();
  if (!in_map || !map) {
    return std::nullopt;
  }
  return compose(*map, *in_map);
}

Team make_team(rclcpp::Node & node, const Frames & frames)
{
  Team team;
  const std::vector<std::string> one_without_name{""};
  for (const auto & name : node.declare_parameter("robot_names", one_without_name)) {
    team.push_back(std::make_unique<Robot>(node, frames, name));
  }
  return team;
}

}  // namespace rrt_exploration
