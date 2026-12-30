#include "rrt_exploration/frames.hpp"

#include <optional>
#include <string>

#include "tf2/exceptions.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rrt_exploration
{

std::optional<Pose2D> lookup(
  const tf2_ros::Buffer & buffer, const std::string & parent, const std::string & child)
{
  if (parent == child) {
    return Pose2D{};
  }
  try {
    const auto t = buffer.lookupTransform(parent, child, tf2::TimePointZero).transform;
    return Pose2D{t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

Frames::Frames(rclcpp::Node & node)
: global_frame_{node.declare_parameter("global_frame", "map")},
  map_frame_{node.declare_parameter("map_frame", "map")},
  base_frame_{node.declare_parameter("base_frame", "base_link")},
  buffer_{node.get_clock()},
  listener_{buffer_, node}
{
}

std::optional<Pose2D> Frames::global_from(const std::string & frame) const
{
  return lookup(buffer_, global_frame_, frame);
}

}  // namespace rrt_exploration
