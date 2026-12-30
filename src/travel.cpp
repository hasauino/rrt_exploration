#include "rrt_exploration/travel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rrt_exploration
{

namespace
{
constexpr int kBlocked = 99;  // In a costmap, the robot collides if its center is there
constexpr int kStraight = 5;  // Length of a step. Integers, because they make the search faster
constexpr int kDiagonal = 7;
constexpr int kUnknownFactor = 2;
constexpr int kLongest = kDiagonal * kUnknownFactor;
constexpr int kMargin = 2;  // Cells. Frontiers can be next to a cell that cannot be reached
constexpr int kNever = std::numeric_limits<int>::max();

// How far it is to the places in a map. The cells have an additional border that is blocked.
class Search
{
public:
  explicit Search(const PlacedGrid & map)
  : resolution_{map.grid.resolution()},
    width_{static_cast<int>(map.grid.msg().info.width) + 2},
    height_{static_cast<int>(map.grid.msg().info.height) + 2},
    factors_(static_cast<std::size_t>(width_) * height_, 0)
  {
    const auto & msg = map.grid.msg();
    const auto & origin = msg.info.origin;
    cells_from_common_ = compose(
      inverse({origin.position.x, origin.position.y, tf2::getYaw(origin.orientation)}),
      map.grid_from_common);
    for (int row = 1; row < height_ - 1; ++row) {
      for (int col = 1; col < width_ - 1; ++col) {
        const auto occupancy = msg.data[(row - 1) * (width_ - 2) + col - 1];
        factors_[row * width_ + col] =
          occupancy >= kBlocked ? 0 : (occupancy < 0 ? kUnknownFactor : 1);
      }
    }
  }

  // In meters. Infinite for the ones without a way.
  std::vector<double> distances(const Point2D & from, const std::vector<Point2D> & to) const
  {
    std::vector<std::vector<int>> targets;  // The cells that count as each place
    std::vector<char> is_target(factors_.size(), false);
    int missing = 0;
    for (const auto & point : to) {
      targets.push_back(cells_at(point));
      for (const int cell : targets.back()) {
        missing += !is_target[cell];
        is_target[cell] = true;
      }
    }

    // Dijkstra's algorithm. No step is longer than the number of buckets, so each one only has
    // cells with the same length.
    std::vector<int> lengths(factors_.size(), kNever);
    std::array<std::vector<int>, kLongest + 1> buckets;
    for (const int cell : cells_at(from)) {
      lengths[cell] = 0;
      buckets[0].push_back(cell);
    }
    const std::array<std::pair<int, int>, 8> steps{{
      {-1, kStraight}, {1, kStraight}, {-width_, kStraight}, {width_, kStraight},
      {-width_ - 1, kDiagonal}, {-width_ + 1, kDiagonal},
      {width_ - 1, kDiagonal}, {width_ + 1, kDiagonal}}};
    std::vector<int> cells;
    int empty = 0;
    for (int length = 0; missing > 0 && empty <= kLongest; ++length) {
      cells.swap(buckets[length % buckets.size()]);
      empty = cells.empty() ? empty + 1 : 0;
      for (const int cell : cells) {
        if (lengths[cell] != length) {
          continue;  // There was a shorter way
        }
        missing -= is_target[cell];
        is_target[cell] = false;
        for (const auto & [offset, step] : steps) {
          const int neighbor = cell + offset;
          const int next = length + step * factors_[neighbor];
          if (factors_[neighbor] != 0 && next < lengths[neighbor]) {
            lengths[neighbor] = next;
            buckets[next % buckets.size()].push_back(neighbor);
          }
        }
      }
      cells.clear();
    }

    std::vector<double> result;
    for (const auto & target : targets) {
      int length = kNever;
      for (const int cell : target) {
        length = std::min(length, lengths[cell]);
      }
      result.push_back(
        length == kNever ? std::numeric_limits<double>::infinity() :
        length * resolution_ / kStraight);
    }
    return result;
  }

private:
  // The cell of the point. If it is blocked, the ones around it that are not.
  std::vector<int> cells_at(const Point2D & point) const
  {
    const auto p = transform(cells_from_common_, point);
    const double col = std::floor(p.x / resolution_) + 1.0;
    const double row = std::floor(p.y / resolution_) + 1.0;
    // Written so that points with NaN are outside too
    if (!(col >= 1.0 && row >= 1.0 && col <= width_ - 2.0 && row <= height_ - 2.0)) {
      return {};
    }
    const int x = static_cast<int>(col);
    const int y = static_cast<int>(row);
    if (factors_[y * width_ + x] != 0) {
      return {y * width_ + x};
    }
    std::vector<int> cells;
    for (int j = std::max(0, y - kMargin); j <= std::min(height_ - 1, y + kMargin); ++j) {
      for (int i = std::max(0, x - kMargin); i <= std::min(width_ - 1, x + kMargin); ++i) {
        if (factors_[j * width_ + i] != 0) {
          cells.push_back(j * width_ + i);
        }
      }
    }
    return cells;
  }

  double resolution_;
  int width_;
  int height_;
  std::vector<unsigned char> factors_;  // How much longer a step to the cell counts. 0 if blocked
  Pose2D cells_from_common_;
};
}  // namespace

std::vector<double> travel_distances(
  const std::vector<PlacedGrid> & maps, const Point2D & from, const std::vector<Point2D> & to)
{
  std::vector<double> result(to.size(), std::numeric_limits<double>::infinity());
  for (const auto & map : maps) {
    const auto distances = Search{map}.distances(from, to);
    for (std::size_t i = 0; i < to.size(); ++i) {
      result[i] = std::min(result[i], distances[i]);
    }
  }
  for (std::size_t i = 0; i < to.size(); ++i) {
    if (std::isinf(result[i])) {
      result[i] = kNoKnownWay + distance(from, to[i]);
    }
  }
  return result;
}

}  // namespace rrt_exploration
