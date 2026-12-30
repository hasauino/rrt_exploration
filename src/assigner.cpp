#include <chrono>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "markers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_exploration/assignment.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/information_gain.hpp"
#include "rrt_exploration/map.hpp"
#include "rrt_exploration/navigator.hpp"
#include "rrt_exploration/robot.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rrt_exploration
{

namespace
{
AssignmentParams declare_assignment_params(rclcpp::Node & node)
{
  AssignmentParams p;
  p.info_multiplier = node.declare_parameter("info_multiplier", p.info_multiplier);
  p.hysteresis_radius = node.declare_parameter("hysteresis_radius", p.hysteresis_radius);
  p.hysteresis_gain = node.declare_parameter("hysteresis_gain", p.hysteresis_gain);
  p.min_info_gain = node.declare_parameter("min_info_gain", p.min_info_gain);
  p.min_goal_change = node.declare_parameter("min_goal_change", p.min_goal_change);
  return p;
}
}  // namespace

// Sends the robots to the frontiers, and says when there is nothing left to explore.
class Assigner : public rclcpp::Node
{
public:
  explicit Assigner(const rclcpp::NodeOptions & options)
  : Node{"assigner", options},
    frames_{*this},
    team_{make_team(*this, frames_)},
    maps_{*this, team_, "map"},
    params_{declare_assignment_params(*this)},
    info_radius_{declare_parameter("info_radius", 1.0)},
    completion_delay_{declare_parameter("completion_delay", 10.0)},
    enabled_{declare_parameter("autostart", true)}
  {
    const Blacklist blacklist{
      declare_parameter("blacklist_radius", 0.5), declare_parameter("blacklist_duration", 60.0)};
    for (const auto & robot : team_) {
      navigators_.push_back(std::make_unique<Navigator>(*this, *robot, blacklist));
    }
    frontiers_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "filtered_points", 10,
      [this](geometry_msgs::msg::PoseArray::ConstSharedPtr msg) {set_frontiers(*msg);});
    shapes_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/shapes", 10);
    complete_pub_ = create_publisher<std_msgs::msg::Bool>(
      "exploration_complete", rclcpp::QoS(1).transient_local());
    set_complete(false);
    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable",
      [this](
        const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response) {
        enable(request->data);
        response->success = true;
      });
    const double rate = declare_parameter("rate", 1.0);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {update();});
  }

private:
  using Marker = visualization_msgs::msg::Marker;

  void enable(bool enabled)
  {
    RCLCPP_INFO(get_logger(), enabled ? "Exploration enabled" : "Exploration disabled");
    enabled_ = enabled;
    nothing_to_do_since_.reset();
    if (!enabled) {
      for (const auto & navigator : navigators_) {
        navigator->cancel();
      }
    }
  }

  void set_frontiers(const geometry_msgs::msg::PoseArray & msg)
  {
    const auto frame = frames_.global_from(msg.header.frame_id);
    if (!frame) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "There is no transform from %s to %s",
        msg.header.frame_id.c_str(), frames_.global_frame().c_str());
      return;
    }
    frontiers_.emplace();
    for (const auto & pose : msg.poses) {
      frontiers_->push_back(transform(*frame, {pose.position.x, pose.position.y}));
    }
  }

  void update()
  {
    publish_shapes();
    if (!enabled_ || !frontiers_) {
      return;
    }

    std::vector<RobotState> robots;
    std::vector<Navigator *> navigators;  // Of these robots
    for (std::size_t i = 0; i < team_.size(); ++i) {
      const auto pose = team_[i]->pose();
      if (navigators_[i]->check_ready() && pose) {
        robots.push_back({pose->position(), navigators_[i]->goal()});
        navigators.push_back(navigators_[i].get());
      } else {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000, "Robot '%s' is not available: %s",
          team_[i]->name().c_str(), pose ? "waiting for Nav2" : "its pose is not known");
      }
    }

    const auto maps = maps_.grids();
    const AssignmentQueries queries{
      [&](const Point2D & p) {return unknown_area(maps, p, info_radius_);},
      [&](const Point2D & a, const Point2D & b) {
        return shared_unknown_area(maps, a, b, info_radius_);
      },
      [&](std::size_t robot, std::size_t frontier) {
        return !navigators[robot]->avoids((*frontiers_)[frontier]);
      }};
    for (const auto & [robot, frontier] : assign(robots, *frontiers_, queries, params_)) {
      navigators[robot]->go_to((*frontiers_)[frontier]);
    }
    check_completion(robots.size() == team_.size());
  }

  void check_completion(bool all_available)
  {
    bool busy = !all_available;
    for (const auto & navigator : navigators_) {
      busy = busy || navigator->goal();
    }
    if (busy) {
      nothing_to_do_since_.reset();
      if (all_available) {
        set_complete(false);
      }
      return;
    }
    if (!nothing_to_do_since_) {
      nothing_to_do_since_ = now();
    } else if ((now() - *nothing_to_do_since_).seconds() >= completion_delay_) {
      set_complete(true);
    }
  }

  void set_complete(bool complete)
  {
    if (complete_ == complete) {
      return;
    }
    if (complete_) {
      RCLCPP_INFO(get_logger(), complete ? "Exploration complete" : "Exploring again");
    }
    complete_ = complete;
    std_msgs::msg::Bool msg;
    msg.data = complete;
    complete_pub_->publish(msg);
  }

  // The robots, and lines to their goals
  void publish_shapes()
  {
    auto msg = std::make_unique<visualization_msgs::msg::MarkerArray>();
    auto positions = make_marker(
      frames_.global_frame(), "robots", Marker::SPHERE_LIST, 0.35, {0.6f, 0.2f, 0.8f});
    auto goals = make_marker(
      frames_.global_frame(), "goals", Marker::LINE_LIST, 0.05, {0.6f, 0.2f, 0.8f});
    for (std::size_t i = 0; i < team_.size(); ++i) {
      if (const auto pose = team_[i]->pose()) {
        positions.points.push_back(to_msg(pose->position()));
        if (const auto & goal = navigators_[i]->goal()) {
          goals.points.push_back(to_msg(pose->position()));
          goals.points.push_back(to_msg(*goal));
        }
      }
    }
    msg->markers = {positions, goals};
    shapes_pub_->publish(std::move(msg));
  }

  Frames frames_;
  Team team_;
  TeamMap maps_;
  AssignmentParams params_;
  double info_radius_;
  double completion_delay_;
  bool enabled_;
  std::vector<std::unique_ptr<Navigator>> navigators_;  // In the order of the team
  std::optional<std::vector<Point2D>> frontiers_;  // In the global frame
  std::optional<rclcpp::Time> nothing_to_do_since_;
  std::optional<bool> complete_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr frontiers_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr shapes_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr complete_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::Assigner)
