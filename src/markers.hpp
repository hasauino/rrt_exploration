#ifndef MARKERS_HPP_
#define MARKERS_HPP_

#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "rrt_exploration/geometry.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rrt_exploration
{

struct Color
{
  float r;
  float g;
  float b;
  float a{1.0f};
};

inline geometry_msgs::msg::Point to_msg(const Point2D & p)
{
  geometry_msgs::msg::Point msg;
  msg.x = p.x;
  msg.y = p.y;
  return msg;
}

// The stamp stays 0 so that RViz uses the latest transform.
inline visualization_msgs::msg::Marker make_marker(
  const std::string & frame, const std::string & ns, int type, double size, const Color & color)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame;
  marker.ns = ns;
  marker.type = type;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = marker.scale.y = marker.scale.z = size;
  marker.color.r = color.r;
  marker.color.g = color.g;
  marker.color.b = color.b;
  marker.color.a = color.a;
  return marker;
}

}  // namespace rrt_exploration

#endif  // MARKERS_HPP_
