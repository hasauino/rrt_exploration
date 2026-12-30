#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rrt_exploration/navigator.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace rrt_exploration
{
namespace
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

constexpr Point2D kFirst{3.0, 0.0};
constexpr Point2D kSecond{0.0, 5.0};

// A navigator, and a Nav2 that accepts every goal and finishes them when the test says so.
class NavigatorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    executor_.add_node(node_);
    server_ = rclcpp_action::create_server<NavigateToPose>(
      node_, "navigate_to_pose",
      [](const rclcpp_action::GoalUUID &, NavigateToPose::Goal::ConstSharedPtr) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<ServerGoalHandle> &) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<ServerGoalHandle> & handle) {accepted_.push_back(handle);});
    auto tf_pub = node_->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).transient_local());
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.rotation.w = 1.0;
    tf2_msgs::msg::TFMessage msg;
    msg.transforms.push_back(t);
    tf_pub->publish(msg);
    ASSERT_TRUE(wait_for([this]() {return robot_.pose() && navigator_.check_ready();}));
  }

  bool wait_for(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!condition()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  }

  // Sends a goal and waits until Nav2 has it.
  void go_to(const Point2D & goal)
  {
    const auto count = accepted_.size() + 1;
    navigator_.go_to(goal);
    ASSERT_TRUE(wait_for([&]() {return accepted_.size() == count;}));
  }

  // Finishes the last goal and waits until the navigator knows.
  void finish(bool success)
  {
    const auto result = std::make_shared<NavigateToPose::Result>();
    if (success) {
      accepted_.back()->succeed(result);
    } else {
      accepted_.back()->abort(result);
    }
    ASSERT_TRUE(wait_for([this]() {return !navigator_.goal();}));
  }

  rclcpp::Node::SharedPtr node_{std::make_shared<rclcpp::Node>("test_navigator")};
  rclcpp::executors::SingleThreadedExecutor executor_;
  Frames frames_{*node_};
  Robot robot_{*node_, frames_, ""};
  Navigator navigator_{*node_, robot_, Blacklist{0.5, 60.0}};
  rclcpp_action::Server<NavigateToPose>::SharedPtr server_;
  std::vector<std::shared_ptr<ServerGoalHandle>> accepted_;
};

TEST_F(NavigatorTest, AvoidsGoalsThatWereReachedOrFailed)
{
  go_to(kFirst);
  finish(true);
  EXPECT_TRUE(navigator_.avoids(kFirst));
  go_to(kSecond);
  finish(false);
  EXPECT_TRUE(navigator_.avoids(kSecond));
}

TEST_F(NavigatorTest, DoesNotTrustResultsRightAfterReplacingAGoal)
{
  for (const bool success : {true, false}) {
    go_to(kFirst);
    go_to(kSecond);
    finish(success);
    EXPECT_FALSE(navigator_.avoids(kSecond));
    EXPECT_TRUE(navigator_.check_ready());
  }
  go_to(kSecond);
  finish(true);
  EXPECT_TRUE(navigator_.avoids(kSecond));
}

TEST_F(NavigatorTest, TrustsLaterResultsOfAGoalThatReplacedAnother)
{
  go_to(kFirst);
  go_to(kSecond);
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  finish(true);
  EXPECT_TRUE(navigator_.avoids(kSecond));
  EXPECT_FALSE(navigator_.avoids(kFirst));
}

}  // namespace
}  // namespace rrt_exploration
