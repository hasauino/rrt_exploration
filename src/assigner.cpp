#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "markers.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_exploration/assignment.hpp"
#include "rrt_exploration/discovery.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/information_gain.hpp"
#include "rrt_exploration/map.hpp"
#include "rrt_exploration/navigator.hpp"
#include "rrt_exploration/robot.hpp"
#include "rrt_exploration/route_assignment.hpp"
#include "rrt_exploration/travel.hpp"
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

// Whether the robots follow routes. Otherwise they bid for the frontiers.
bool declare_uses_routes(rclcpp::Node & node)
{
  const auto strategy = node.declare_parameter("strategy", "route");
  if (strategy != "market" && strategy != "route") {
    throw std::invalid_argument{"strategy is '" + strategy + "', but has to be market or route"};
  }
  return strategy == "route";
}

constexpr double kSearchTime = 1.0;  // Seconds that the detectors need to search a new map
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
    costmaps_{*this, team_, "global_costmap/costmap"},
    uses_routes_{declare_uses_routes(*this)},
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
    discoveries_.resize(team_.size(), Discovery{kSearchTime});
    routes_.resize(team_.size());
    avoided_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("avoided_places", 10);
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
      routes_.assign(team_.size(), {});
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
    publish_avoided_places();
    publish_shapes();
    if (!enabled_ || !frontiers_) {
      return;
    }

    std::vector<RobotState> robots;
    auto & indices = available_;  // Of these robots in the team
    indices.clear();
    for (std::size_t i = 0; i < team_.size(); ++i) {
      const auto pose = team_[i]->pose();
      if (navigators_[i]->check_ready() && pose) {
        robots.push_back({pose->position(), navigators_[i]->goal()});
        indices.push_back(i);
      } else {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000, "Robot '%s' is not available: %s",
          team_[i]->name().c_str(), pose ? "waiting for Nav2" : "its pose is not known");
      }
    }

    if (uses_routes_) {
      follow_routes(robots, indices);
    } else {
      bid(robots, indices);
    }
    check_completion(robots.size() == team_.size());
  }

  void bid(const std::vector<RobotState> & robots, const std::vector<std::size_t> & indices)
  {
    const auto maps = maps_.grids();
    const AssignmentQueries queries{
      [&](const Point2D & p) {return unknown_area(maps, p, info_radius_);},
      [&](const Point2D & a, const Point2D & b) {
        return shared_unknown_area(maps, a, b, info_radius_);
      },
      [&](std::size_t robot, std::size_t frontier) {
        return !navigators_[indices[robot]]->avoids((*frontiers_)[frontier]);
      }};
    for (const auto & [robot, frontier] : assign(robots, *frontiers_, queries, params_)) {
      navigators_[indices[robot]]->go_to((*frontiers_)[frontier]);
    }
  }

  void follow_routes(std::vector<RobotState> robots, const std::vector<std::size_t> & indices)
  {
    const auto maps = maps_.grids();
    const auto costmaps = costmaps_.grids();
    const RouteQueries queries{
      [&](const Point2D & p) {return unexplored_area(maps, p, info_radius_);},
      [&](std::size_t robot, std::size_t frontier) {
        return !navigators_[indices[robot]]->avoids((*frontiers_)[frontier]);
      },
      [&](const Point2D & from, const std::vector<Point2D> & to) {
        return travel_distances(costmaps, from, to);
      }};
    const double time = now().seconds();
    for (std::size_t r = 0; r < robots.size(); ++r) {
      const auto & goal = robots[r].goal;
      const bool exploring = goal && std::any_of(
        frontiers_->begin(), frontiers_->end(), [&](const Point2D & p) {
          return distance(p, *goal) <= params_.min_goal_change &&
                 queries.gain(p) >= params_.min_info_gain;
        });
      auto & discovery = discoveries_[indices[r]];
      discovery.update(exploring, maps_.received_at(indices[r]), time);
      robots[r].discovering = discovery.is_pending(time);
      robots[r].route = routes_[indices[r]];
    }

    const auto plan = plan_routes(
      robots, *frontiers_, queries,
      {.min_info_gain = params_.min_info_gain, .vicinity = params_.hysteresis_radius,
        .min_goal_change = params_.min_goal_change});
    routes_.assign(team_.size(), {});
    for (std::size_t r = 0; r < robots.size(); ++r) {
      routes_[indices[r]] = plan.routes[r];
      auto & navigator = *navigators_[indices[r]];
      const auto & goal = plan.goals[r];
      if (!goal) {
        navigator.cancel();
      } else if (!robots[r].goal || distance(*goal, *robots[r].goal) > 0.0) {
        navigator.go_to(*goal);
        discoveries_[indices[r]].restart();
      }
    }
  }

  // The ones that no robot should visit, so that the filter picks other points for their regions
  void publish_avoided_places()
  {
    geometry_msgs::msg::PoseArray msg;
    msg.header.stamp = now();
    msg.header.frame_id = frames_.global_frame();
    if (!available_.empty()) {
      // The frontiers too, because the radius that the filter uses can be smaller
      auto places = navigators_[available_.front()]->avoided_places();
      if (frontiers_) {
        places.insert(places.end(), frontiers_->begin(), frontiers_->end());
      }
      for (const auto & place : places) {
        const bool avoided_by_all = std::all_of(
          available_.begin(), available_.end(),
          [&](std::size_t robot) {return navigators_[robot]->avoids(place);});
        if (avoided_by_all) {
          msg.poses.emplace_back().position = to_msg(place);
        }
      }
    }
    avoided_pub_->publish(msg);
  }

  void check_completion(bool all_available)
  {
    bool busy = !all_available;
    for (std::size_t i = 0; i < team_.size(); ++i) {
      // A robot can be waiting for the frontiers that it discovered
      busy = busy || navigators_[i]->goal() ||
        (uses_routes_ && discoveries_[i].is_pending(now().seconds()));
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

  // The robots, lines to their goals and their routes
  void publish_shapes()
  {
    auto msg = std::make_unique<visualization_msgs::msg::MarkerArray>();
    auto positions = make_marker(
      frames_.global_frame(), "robots", Marker::SPHERE_LIST, 0.35, {0.6f, 0.2f, 0.8f});
    auto goals = make_marker(
      frames_.global_frame(), "goals", Marker::LINE_LIST, 0.05, {0.6f, 0.2f, 0.8f});
    auto routes = make_marker(
      frames_.global_frame(), "routes", Marker::LINE_LIST, 0.05, {0.6f, 0.2f, 0.8f, 0.4f});
    for (std::size_t i = 0; i < team_.size(); ++i) {
      for (std::size_t stop = 1; stop < routes_[i].size(); ++stop) {
        routes.points.push_back(to_msg(routes_[i][stop - 1]));
        routes.points.push_back(to_msg(routes_[i][stop]));
      }
      if (const auto pose = team_[i]->pose()) {
        positions.points.push_back(to_msg(pose->position()));
        if (const auto & goal = navigators_[i]->goal()) {
          goals.points.push_back(to_msg(pose->position()));
          goals.points.push_back(to_msg(*goal));
        }
      }
    }
    msg->markers = {positions, goals, routes};
    shapes_pub_->publish(std::move(msg));
  }

  Frames frames_;
  Team team_;
  TeamMap maps_;
  TeamMap costmaps_;
  bool uses_routes_;
  AssignmentParams params_;
  double info_radius_;
  double completion_delay_;
  bool enabled_;
  std::vector<std::unique_ptr<Navigator>> navigators_;  // In the order of the team
  std::vector<std::size_t> available_;  // The robots that got goals in the last update
  std::vector<Discovery> discoveries_;  // In the order of the team
  std::vector<std::vector<Point2D>> routes_;  // In the order of the team, in the global frame
  std::optional<std::vector<Point2D>> frontiers_;  // In the global frame
  std::optional<rclcpp::Time> nothing_to_do_since_;
  std::optional<bool> complete_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr frontiers_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr avoided_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr shapes_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr complete_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::Assigner)
