#include "rrt_exploration/rrt.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace rrt_exploration
{

std::optional<Point2D> Rrt::grow(const Grid & grid)
{
  const auto bounds = grid.bounds();
  const double padding = params_.sampling_padding;
  std::uniform_real_distribution<double> x{bounds.min.x - padding, bounds.max.x + padding};
  std::uniform_real_distribution<double> y{bounds.min.y - padding, bounds.max.y + padding};
  const double sample_x = x(random_);
  return grow_towards(grid, {sample_x, y(random_)});
}

std::optional<Point2D> Rrt::grow_towards(const Grid & grid, const Point2D & sample)
{
  const auto parent = nearest(sample);
  const auto start = nodes_[parent].position;
  const double to_sample = distance(start, sample);
  const double length = std::min(params_.eta, to_sample);
  if (length <= 0.0) {
    return std::nullopt;
  }

  // Half a cell per step, so that no cell is skipped except where the branch only clips a corner.
  const int steps = static_cast<int>(std::ceil(length / (0.5 * grid.resolution())));
  auto last_free = start;
  for (int i = 1; i <= steps; ++i) {
    const double ratio = length / to_sample * i / steps;
    const Point2D p{
      start.x + ratio * (sample.x - start.x), start.y + ratio * (sample.y - start.y)};
    switch (grid.cell_at(p)) {
      case Grid::Cell::Occupied:
        return std::nullopt;
      case Grid::Cell::Unknown:
        if (grid.is_unexplored(p)) {
          return last_free;
        }
        break;
      case Grid::Cell::Free:
        last_free = p;
        break;
    }
  }
  if (distance(nodes_[nearest(last_free)].position, last_free) >= params_.min_node_spacing) {
    nodes_.push_back({last_free, parent});
  }
  return std::nullopt;
}

void Rrt::prune(const Grid & grid)
{
  std::vector<Node> kept;
  std::vector<std::optional<std::size_t>> new_index(nodes_.size());
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (grid.cell_at(nodes_[i].position) != Grid::Cell::Free) {
      continue;
    }
    new_index[i] = kept.size();
    // Parents come before their children, so their new index is already known.
    const auto parent = nodes_[i].parent;
    kept.push_back({nodes_[i].position, parent ? new_index[*parent] : std::nullopt});
  }
  nodes_ = std::move(kept);
}

std::size_t Rrt::nearest(const Point2D & p) const
{
  const auto closer = [&p](const Node & a, const Node & b) {
      return distance(a.position, p) < distance(b.position, p);
    };
  return static_cast<std::size_t>(
    std::min_element(nodes_.begin(), nodes_.end(), closer) - nodes_.begin());
}

}  // namespace rrt_exploration
