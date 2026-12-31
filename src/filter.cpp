#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "markers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/information_gain.hpp"
#include "rrt_exploration/map.hpp"
#include "rrt_exploration/robot.hpp"

namespace rrt_exploration
{

// Collects the points from all the detectors, drops the ones that are explored, too close to an
// obstacle or that no robot should visit, and leaves one for each region.
class Filter : public rclcpp::Node
{
public:
  explicit Filter(const rclcpp::NodeOptions & options)
  : Node{"filter", options},
    frames_{*this},
    team_{make_team(*this, frames_)},
    maps_{*this, team_, "map"},
    costmaps_{*this, team_, "global_costmap/costmap"},
    bandwidth_{declare_parameter("cluster_bandwidth", 1.5)},
    costmap_threshold_{declare_parameter("costmap_clearing_threshold", 70)},
    info_radius_{declare_parameter("info_radius", 0.5)},
    min_info_gain_{declare_parameter("min_info_gain", 0.2)}
  {
    frontiers_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("filtered_points", 10);
    shapes_pub_ = create_publisher<Marker>("~/shapes", 10);
    points_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "detected_points", 1000,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {add(*msg);});
    avoided_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "avoided_places", 10,
      [this](geometry_msgs::msg::PoseArray::ConstSharedPtr msg) {set_avoided_places(*msg);});
    const double rate = declare_parameter("rate", 5.0);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {filter();});
  }

private:
  using Marker = visualization_msgs::msg::Marker;

  void add(const geometry_msgs::msg::PointStamped & msg)
  {
    if (const auto frame = global_from(msg.header.frame_id)) {
      frontiers_.push_back(transform(*frame, {msg.point.x, msg.point.y}));
    }
  }

  void set_avoided_places(const geometry_msgs::msg::PoseArray & msg)
  {
    if (const auto frame = global_from(msg.header.frame_id)) {
      avoided_places_.clear();
      for (const auto & pose : msg.poses) {
        avoided_places_.push_back(transform(*frame, {pose.position.x, pose.position.y}));
      }
    }
  }

  std::optional<Pose2D> global_from(const std::string & frame)
  {
    const auto pose = frames_.global_from(frame);
    if (!pose) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring points in %s: there is no transform from it to %s",
        frame.c_str(), frames_.global_frame().c_str());
    }
    return pose;
  }

  void filter()
  {
    const auto maps = maps_.grids();
    if (maps.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for a map");
      return;
    }
    const auto costmaps = costmaps_.grids();
    std::erase_if(
      frontiers_, [&](const Point2D & p) {
        return is_avoided(p) || is_near_obstacle(costmaps, p) ||
               unexplored_area(maps, p, info_radius_) < min_info_gain_;
      });
    // Last, so that the point that stands for a region is one that can be visited
    frontiers_ = merge_regions(frontiers_, maps, bandwidth_);
    publish();
  }

  bool is_avoided(const Point2D & p) const
  {
    return std::any_of(
      avoided_places_.begin(), avoided_places_.end(),
      [&](const Point2D & place) {return distance(place, p) <= info_radius_;});
  }

  bool is_near_obstacle(const std::vector<PlacedGrid> & costmaps, const Point2D & p) const
  {
    return std::any_of(
      costmaps.begin(), costmaps.end(), [&](const PlacedGrid & costmap) {
        const auto cost = costmap.grid.occupancy_at(transform(costmap.grid_from_common, p));
        return cost && *cost > costmap_threshold_;
      });
  }

  void publish()
  {
    auto msg = std::make_unique<geometry_msgs::msg::PoseArray>();
    msg->header.stamp = now();
    msg->header.frame_id = frames_.global_frame();
    auto shapes = std::make_unique<Marker>(
      make_marker(
        frames_.global_frame(), "filtered_points", Marker::POINTS, 0.2, {0.0f, 0.8f, 0.0f}));
    for (const auto & p : frontiers_) {
      geometry_msgs::msg::Pose pose;
      pose.position = to_msg(p);
      msg->poses.push_back(pose);
      shapes->points.push_back(pose.position);
    }
    frontiers_pub_->publish(std::move(msg));
    shapes_pub_->publish(std::move(shapes));
  }

  Frames frames_;
  Team team_;
  TeamMap maps_;
  TeamMap costmaps_;
  double bandwidth_;
  std::int64_t costmap_threshold_;
  double info_radius_;
  double min_info_gain_;
  std::vector<Point2D> frontiers_;  // In the global frame
  std::vector<Point2D> avoided_places_;  // In the global frame. Empty if nobody publishes them
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr frontiers_pub_;
  rclcpp::Publisher<Marker>::SharedPtr shapes_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr points_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr avoided_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::Filter)
