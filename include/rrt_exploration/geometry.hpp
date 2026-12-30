#ifndef RRT_EXPLORATION__GEOMETRY_HPP_
#define RRT_EXPLORATION__GEOMETRY_HPP_

#include <cmath>

namespace rrt_exploration
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

// A pose, or equally the transform from the frame at that pose to its parent frame.
struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  Point2D position() const {return {x, y};}
};

inline double distance(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

// Point given in the child frame, expressed in the parent frame.
inline Point2D transform(const Pose2D & parent_from_child, const Point2D & p)
{
  const double c = std::cos(parent_from_child.yaw);
  const double s = std::sin(parent_from_child.yaw);
  return {parent_from_child.x + c * p.x - s * p.y, parent_from_child.y + s * p.x + c * p.y};
}

inline Pose2D compose(const Pose2D & a_from_b, const Pose2D & b_from_c)
{
  const auto p = transform(a_from_b, b_from_c.position());
  return {p.x, p.y, std::remainder(a_from_b.yaw + b_from_c.yaw, 2.0 * M_PI)};
}

inline Pose2D inverse(const Pose2D & pose)
{
  const auto p = transform({0.0, 0.0, -pose.yaw}, {-pose.x, -pose.y});
  return {p.x, p.y, -pose.yaw};
}

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__GEOMETRY_HPP_
