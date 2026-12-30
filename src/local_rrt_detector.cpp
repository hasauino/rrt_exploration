#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_detector.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/robot.hpp"

namespace rrt_exploration
{

// Finds frontiers close to one robot, on that robot's own map. The tree starts again from the
// robot every time it finds one.
class LocalRrtDetector : public RrtDetector
{
public:
  explicit LocalRrtDetector(const rclcpp::NodeOptions & options)
  : RrtDetector{"local_rrt_detector", options, {0.93f, 0.36f, 0.04f}},
    frames_{*this},
    robot_{*this, frames_, declare_parameter("robot_name", "")}
  {
    start(robot_.topic("map"), robot_.map_frame());
  }

private:
  std::vector<Point2D> roots() override
  {
    const auto pose = robot_.pose_in_map();
    return pose ? std::vector<Point2D>{pose->position()} : std::vector<Point2D>{};
  }

  void on_frontier(Rrt & tree) override {tree.clear();}

  Frames frames_;
  Robot robot_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::LocalRrtDetector)
