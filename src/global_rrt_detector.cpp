#include <string>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "rrt_detector.hpp"
#include "rrt_exploration/frames.hpp"
#include "rrt_exploration/robot.hpp"

namespace rrt_exploration
{

// Finds frontiers in the whole map, with one tree that starts at the robots and keeps growing.
class GlobalRrtDetector : public RrtDetector
{
public:
  explicit GlobalRrtDetector(const rclcpp::NodeOptions & options)
  : RrtDetector{"global_rrt_detector", options, {0.04f, 0.36f, 0.93f}},
    frames_{*this},
    team_{make_team(*this, frames_)},
    frame_{declare_parameter("frame", frames_.global_frame())}
  {
    start("map", frame_);
  }

private:
  std::vector<Point2D> roots() override
  {
    std::vector<Point2D> roots;
    if (const auto map = frames_.global_from(frame_)) {
      for (const auto & robot : team_) {
        if (const auto pose = robot->pose()) {
          roots.push_back(transform(inverse(*map), pose->position()));
        }
      }
    }
    return roots;
  }

  Frames frames_;
  Team team_;
  std::string frame_;
};

}  // namespace rrt_exploration

RCLCPP_COMPONENTS_REGISTER_NODE(rrt_exploration::GlobalRrtDetector)
