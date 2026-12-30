#ifndef RRT_EXPLORATION__FRAMES_HPP_
#define RRT_EXPLORATION__FRAMES_HPP_

#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rrt_exploration/geometry.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace rrt_exploration
{

// Latest pose of the child frame in the parent frame, or nullopt if it is not available.
std::optional<Pose2D> lookup(
  const tf2_ros::Buffer & buffer, const std::string & parent, const std::string & child);

// Frame names, and the transforms on /tf. Declares the parameters global_frame, map_frame and
// base_frame.
class Frames
{
public:
  explicit Frames(rclcpp::Node & node);

  // The frame shared by all the robots.
  const std::string & global_frame() const {return global_frame_;}

  // Names of the map and base frames in a robot's own transforms, without the robot's name.
  const std::string & map_frame() const {return map_frame_;}
  const std::string & base_frame() const {return base_frame_;}

  const tf2_ros::Buffer & buffer() const {return buffer_;}

  // Pose of a frame in the global frame.
  std::optional<Pose2D> global_from(const std::string & frame) const;

private:
  RCLCPP_DISABLE_COPY(Frames)

  std::string global_frame_;
  std::string map_frame_;
  std::string base_frame_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__FRAMES_HPP_
