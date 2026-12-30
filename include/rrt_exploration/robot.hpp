#ifndef RRT_EXPLORATION__ROBOT_HPP_
#define RRT_EXPLORATION__ROBOT_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/geometry.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.hpp"

namespace rrt_exploration
{

// Where a robot is and what its topics and frames are called.
//
// A robot with a name has its topics and transforms in a namespace: robot_1/map, robot_1/tf. The
// frames in there have the same names for every robot, so outside of it, its map frame is called
// robot_1/map. A robot with an empty name uses the node's own namespace and /tf.
class Robot
{
public:
  // The frames must outlive the robot.
  Robot(rclcpp::Node & node, const Frames & frames, const std::string & name);

  const std::string & name() const {return name_;}

  // Name of one of the robot's topics or actions.
  std::string topic(const std::string & topic) const;

  // Unique name of the robot's map frame.
  std::string map_frame() const;

  // Name of the same frame in the robot's own transforms, which is what its nodes use.
  const std::string & map_frame_in_own_tf() const {return frames_.map_frame();}

  // Pose of the robot in its own map.
  std::optional<Pose2D> pose_in_map() const;

  // Pose of the origin of the robot's map in the global frame.
  std::optional<Pose2D> map_pose() const;

  // Pose of the robot in the global frame.
  std::optional<Pose2D> pose() const;

private:
  RCLCPP_DISABLE_COPY(Robot)

  std::string name_;
  const Frames & frames_;
  std::optional<tf2_ros::Buffer> own_buffer_;  // Only if the robot has a name
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
};

using Team = std::vector<std::unique_ptr<Robot>>;

// Creates the robots listed in the parameter robot_names, which this declares. The default is one
// robot without a name.
Team make_team(rclcpp::Node & node, const Frames & frames);

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__ROBOT_HPP_
