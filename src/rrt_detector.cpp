#include "rrt_detector.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <utility>

namespace rrt_exploration
{

namespace
{
using Marker = visualization_msgs::msg::Marker;
using namespace std::chrono_literals;

constexpr float kTreeAlpha = 0.35f;  // The map should stay visible
constexpr double kSameFrontier = 0.1;  // Closer points are not published again soon, in meters
constexpr double kPeriod = 0.05;  // Seconds between two batches of branches

Rrt make_tree(rclcpp::Node & node)
{
  Rrt::Params params;
  params.eta = node.declare_parameter("eta", params.eta);
  params.min_node_spacing = node.declare_parameter("min_node_spacing", params.min_node_spacing);
  params.sampling_padding = node.declare_parameter("sampling_padding", params.sampling_padding);
  const auto seed = node.declare_parameter("seed", 0);
  return Rrt{params, seed == 0 ? std::random_device{}() : static_cast<unsigned int>(seed)};
}
}  // namespace

RrtDetector::RrtDetector(
  const std::string & name, const rclcpp::NodeOptions & options, const Color & tree_color)
: Node{name, options},
  tree_{make_tree(*this)},
  tree_color_{tree_color.r, tree_color.g, tree_color.b, kTreeAlpha}
{
}

void RrtDetector::start(const std::string & map_topic, const std::string & frame)
{
  frame_ = frame;
  map_.emplace(*this, map_topic);
  frontier_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("detected_points", 1000);
  shapes_pub_ = create_publisher<Marker>("~/shapes", 10);
  const double rate = declare_parameter("rate", 5000.0);
  const int branches = std::max(1, static_cast<int>(std::lround(rate * kPeriod)));
  grow_timer_ = create_wall_timer(
    std::chrono::duration<double>(branches / rate), [this, branches]() {grow(branches);});
  shapes_timer_ = create_wall_timer(500ms, [this]() {publish_shapes();});
}

void RrtDetector::grow(int branches)
{
  if (!map_->grid()) {
    return;
  }
  const auto & grid = *map_->grid();
  if (map_version_ != map_->version()) {
    map_version_ = map_->version();
    tree_.prune(grid);
  }
  for (int i = 0; i < branches; ++i) {
    if (tree_.empty()) {
      for (const auto & root : roots()) {
        tree_.add_root(root);
      }
      if (tree_.empty()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Waiting for the pose of the robot in %s",
          frame_.c_str());
        return;
      }
    }
    if (const auto frontier = tree_.grow(grid)) {
      publish_frontier(*frontier);
      on_frontier(tree_);
    }
  }
}

void RrtDetector::publish_frontier(const Point2D & frontier)
{
  const bool is_repeated = std::any_of(
    recent_frontiers_.begin(), recent_frontiers_.end(),
    [&frontier](const Point2D & p) {return distance(p, frontier) < kSameFrontier;});
  if (is_repeated) {
    return;
  }
  auto msg = std::make_unique<geometry_msgs::msg::PointStamped>();
  msg->header.stamp = now();
  msg->header.frame_id = frame_;
  msg->point = to_msg(frontier);
  frontier_pub_->publish(std::move(msg));
  recent_frontiers_.push_back(frontier);
}

void RrtDetector::publish_shapes()
{
  auto tree = std::make_unique<Marker>(
    make_marker(frame_, "tree", Marker::LINE_LIST, 0.03, tree_color_));
  for (const auto & node : tree_.nodes()) {
    if (node.parent) {
      tree->points.push_back(to_msg(tree_.nodes()[*node.parent].position));
      tree->points.push_back(to_msg(node.position));
    }
  }
  shapes_pub_->publish(std::move(tree));

  auto frontiers = std::make_unique<Marker>(
    make_marker(frame_, "detected_points", Marker::POINTS, 0.15, {1.0f, 0.0f, 0.0f}));
  for (const auto & p : recent_frontiers_) {
    frontiers->points.push_back(to_msg(p));
  }
  recent_frontiers_.clear();
  shapes_pub_->publish(std::move(frontiers));
}

}  // namespace rrt_exploration
