#ifndef RRT_EXPLORATION__RRT_HPP_
#define RRT_EXPLORATION__RRT_HPP_

#include <cstddef>
#include <optional>
#include <random>
#include <vector>

#include "rrt_exploration/geometry.hpp"
#include "rrt_exploration/grid.hpp"
#include "rrt_exploration/point_index.hpp"

namespace rrt_exploration
{

// Rapidly-exploring random tree that grows through free space until it reaches unexplored space.
class Rrt
{
public:
  struct Params
  {
    double eta{1.0};  // Longest branch, in meters
    double min_node_spacing{0.2};  // Closer nodes are not added, which bounds the tree's size
    double sampling_padding{1.0};  // Samples are drawn from the map plus this margin, in meters
  };

  struct Node
  {
    Point2D position;
    std::optional<std::size_t> parent;  // Roots have none
  };

  Rrt(const Params & params, unsigned int seed)
  : params_{params}, random_{seed} {}

  void add_root(const Point2D & position) {add({position, std::nullopt});}

  void clear();

  bool empty() const {return nodes_.empty();}

  const std::vector<Node> & nodes() const {return nodes_;}

  // Draws a random point and grows the tree towards it. Returns the last free point before
  // unexplored space if the new branch reached it. The tree must not be empty.
  std::optional<Point2D> grow(const Grid & grid);

  // Same, towards the given point.
  std::optional<Point2D> grow_towards(const Grid & grid, const Point2D & sample);

  // Removes the nodes that are not in free space, for example after SLAM corrected the map.
  void prune(const Grid & grid);

private:
  void add(const Node & node);
  void build_index(const Grid & grid);

  Params params_;
  std::mt19937 random_;
  std::vector<Node> nodes_;
  std::optional<PointIndex> index_;  // Of the nodes. Built when it is needed
};

}  // namespace rrt_exploration

#endif  // RRT_EXPLORATION__RRT_HPP_
