#include "rrt_exploration/opencv_frontiers.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rrt_exploration
{

namespace
{
constexpr int kMinCells = 5;  // Shorter edges are gaps between the laser's rays
constexpr int kOccupied = 50;
}  // namespace

std::vector<Point2D> find_frontiers(const Grid & grid)
{
  const auto & msg = grid.msg();
  const cv::Mat cells(
    static_cast<int>(msg.info.height), static_cast<int>(msg.info.width), CV_8SC1,
    const_cast<int8_t *>(msg.data.data()));

  // One cell of unknown space around the map, so that free cells on its edge are frontiers too.
  cv::Mat map;
  cv::copyMakeBorder(cells, map, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(-1));

  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
  cv::Mat near_unknown, near_obstacle;
  cv::dilate(map < 0, near_unknown, kernel);
  cv::dilate(map > kOccupied, near_obstacle, kernel, {-1, -1}, 2);
  const cv::Mat frontier = (map >= 0) & (map <= kOccupied) & near_unknown & ~near_obstacle;

  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(frontier, labels, stats, centroids);

  // The centroid of a curved edge can be anywhere: use the cell of the edge that is closest to it.
  std::vector<cv::Point> closest(count);
  std::vector<double> closest_distance(count, std::numeric_limits<double>::infinity());
  for (int row = 0; row < labels.rows; ++row) {
    for (int col = 0; col < labels.cols; ++col) {
      const int label = labels.at<int>(row, col);
      if (label == 0) {
        continue;
      }
      const double d = std::hypot(
        col - centroids.at<double>(label, 0), row - centroids.at<double>(label, 1));
      if (d < closest_distance[label]) {
        closest_distance[label] = d;
        closest[label] = {col, row};
      }
    }
  }

  const auto & origin = msg.info.origin;
  const Pose2D grid_origin{origin.position.x, origin.position.y, tf2::getYaw(origin.orientation)};
  std::vector<Point2D> frontiers;
  for (int label = 1; label < count; ++label) {
    if (stats.at<int>(label, cv::CC_STAT_AREA) >= kMinCells) {
      // Minus the border, plus half a cell to get its center
      frontiers.push_back(
        transform(
          grid_origin, {(closest[label].x - 0.5) * grid.resolution(),
            (closest[label].y - 0.5) * grid.resolution()}));
    }
  }
  return frontiers;
}

}  // namespace rrt_exploration
