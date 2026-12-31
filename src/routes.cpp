#include "rrt_exploration/routes.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace rrt_exploration
{

namespace
{
constexpr std::size_t kMaxExact = 12;  // Every stop more makes the exact solution 3 times slower
constexpr std::size_t kMaxChain = 3;  // Stops that are moved together
constexpr std::size_t kGroup = 6;  // Stops that are planned again together
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kTolerance = 1e-9;

// Sets of stops are numbers with one bit for each stop.
using Set = std::size_t;

bool contains(Set set, std::size_t stop) {return (set >> stop) & 1;}

// The shortest routes of one robot through every set of stops (Held-Karp algorithm).
class RobotRoutes
{
public:
  RobotRoutes(const RouteCosts & costs, std::size_t robot)
  : costs_{costs},
    start_{costs.from_robot[robot]},
    stops_{start_.size()},
    lengths_(std::size_t{1} << stops_, 0.0),
    ending_at_((std::size_t{1} << stops_) * stops_, kInfinity)
  {
    for (Set set = 1; set < lengths_.size(); ++set) {
      lengths_[set] = kInfinity;
      for (std::size_t last = 0; last < stops_; ++last) {
        if (!contains(set, last) || start_[last] == kInfinity) {
          continue;
        }
        const Set before = set & ~(Set{1} << last);
        double & length = ending_at_[set * stops_ + last];
        if (before == 0) {
          length = start_[last];
        }
        for (std::size_t stop = 0; stop < stops_; ++stop) {
          if (contains(before, stop)) {
            length = std::min(length, through(before, stop, last));
          }
        }
        lengths_[set] = std::min(lengths_[set], length);
      }
    }
  }

  // Infinite if the robot may not go to all of them.
  double length(Set set) const {return lengths_[set];}

  std::vector<std::size_t> route(Set set) const
  {
    std::vector<std::size_t> route;
    std::optional<std::size_t> next;
    while (set != 0) {
      std::optional<std::size_t> best;
      double shortest = kInfinity;
      for (std::size_t stop = 0; stop < stops_; ++stop) {
        const double length =
          !contains(set, stop) ? kInfinity :
          next ? through(set, stop, *next) : ending_at_[set * stops_ + stop];
        if (length < shortest) {
          shortest = length;
          best = stop;
        }
      }
      route.push_back(*best);
      set &= ~(Set{1} << *best);
      next = best;
    }
    std::reverse(route.begin(), route.end());
    return route;
  }

private:
  // Length of the shortest route through the set that ends at one of its stops and then goes on.
  double through(Set set, std::size_t stop, std::size_t next) const
  {
    return ending_at_[set * stops_ + stop] + costs_.between[stop][next];
  }

  const RouteCosts & costs_;
  const std::vector<double> & start_;
  std::size_t stops_;
  std::vector<double> lengths_;  // By set
  std::vector<double> ending_at_;  // By set and last stop
};

// The best split of the stops between the robots. Combine calculates what is minimized from the
// value for the other robots and the length of the route of one robot.
template<typename Combine>
std::vector<Set> split(const std::vector<RobotRoutes> & robots, Set all, Combine combine)
{
  // By number of robots and set: the best value, and what the last of these robots visits
  std::vector<std::vector<double>> values;
  std::vector<std::vector<Set>> shares;
  for (const auto & robot : robots) {
    std::vector<double> value(all + 1, kInfinity);
    std::vector<Set> share(all + 1, 0);
    for (Set set = 0; set <= all; ++set) {
      if (values.empty()) {
        value[set] = combine(0.0, robot.length(set));
        share[set] = set;
        continue;
      }
      for (Set part = set; ; part = (part - 1) & set) {  // All the subsets, down to the empty one
        const double candidate = combine(values.back()[set & ~part], robot.length(part));
        if (candidate < value[set]) {
          value[set] = candidate;
          share[set] = part;
        }
        if (part == 0) {
          break;
        }
      }
    }
    values.push_back(std::move(value));
    shares.push_back(std::move(share));
  }

  std::vector<Set> result(robots.size());
  for (std::size_t r = robots.size(); r-- > 0; ) {
    result[r] = shares[r][all];
    all &= ~result[r];
  }
  return result;
}

Routes exact_routes(const RouteCosts & costs, std::size_t stops)
{
  std::vector<RobotRoutes> robots;
  for (std::size_t r = 0; r < costs.from_robot.size(); ++r) {
    robots.emplace_back(costs, r);
  }
  const Set all = (Set{1} << stops) - 1;
  const auto fastest = split(
    robots, all, [](double others, double length) {return std::max(others, length);});
  double limit = 0.0;
  for (std::size_t r = 0; r < robots.size(); ++r) {
    limit = std::max(limit, robots[r].length(fastest[r]));
  }
  const auto shares = split(
    robots, all, [limit](double others, double length) {
      return length <= limit + kTolerance ? others + length : kInfinity;
    });
  Routes routes;
  for (std::size_t r = 0; r < robots.size(); ++r) {
    routes.push_back(robots[r].route(shares[r]));
  }
  return routes;
}

struct Score
{
  double longest{0.0};
  double sum{0.0};

  bool operator<(const Score & other) const
  {
    return longest < other.longest - kTolerance ||
           (longest <= other.longest + kTolerance && sum < other.sum - kTolerance);
  }
};

// Infinite if the robot may not go to all the stops.
double length(const RouteCosts & costs, std::size_t robot, const std::vector<std::size_t> & route)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < route.size(); ++i) {
    if (costs.from_robot[robot][route[i]] == kInfinity) {
      return kInfinity;
    }
    sum += i == 0 ? costs.from_robot[robot][route[i]] : costs.between[route[i - 1]][route[i]];
  }
  return sum;
}

Score score(const RouteCosts & costs, const Routes & routes)
{
  Score score;
  for (std::size_t r = 0; r < routes.size(); ++r) {
    const double route_length = length(costs, r, routes[r]);
    score.longest = std::max(score.longest, route_length);
    score.sum += route_length;
  }
  return score;
}

// The best of all the ways to insert the stops, which stay together, in this order or reversed.
Routes insert(const RouteCosts & costs, Routes routes, std::vector<std::size_t> chain)
{
  std::vector<double> lengths;
  for (std::size_t r = 0; r < routes.size(); ++r) {
    lengths.push_back(length(costs, r, routes[r]));
  }
  const double sum = std::accumulate(lengths.begin(), lengths.end(), 0.0);
  std::size_t robot = 0;
  std::size_t position = 0;
  bool is_turned = false;
  Score best{kInfinity, kInfinity};
  for (const bool turned : {false, true}) {
    for (std::size_t r = 0; r < routes.size(); ++r) {
      const auto & from_robot = costs.from_robot[r];
      if (std::any_of(
          chain.begin(), chain.end(),
          [&](std::size_t stop) {return from_robot[stop] == kInfinity;}))
      {
        continue;
      }
      double others = 0.0;
      for (std::size_t other = 0; other < routes.size(); ++other) {
        others = other == r ? others : std::max(others, lengths[other]);
      }
      const double chain_length = length(costs, r, chain) - from_robot[chain.front()];
      const auto & route = routes[r];
      for (std::size_t i = 0; i <= route.size(); ++i) {
        const auto & from = i == 0 ? from_robot : costs.between[route[i - 1]];
        double more = from[chain.front()] + chain_length;
        if (i < route.size()) {
          more += costs.between[chain.back()][route[i]] - from[route[i]];
        }
        const Score candidate{std::max(others, lengths[r] + more), sum + more};
        if (candidate < best) {
          best = candidate;
          robot = r;
          position = i;
          is_turned = turned;
        }
      }
    }
    std::reverse(chain.begin(), chain.end());
  }
  if (is_turned) {
    std::reverse(chain.begin(), chain.end());
  }
  routes[robot].insert(routes[robot].begin() + position, chain.begin(), chain.end());
  return routes;
}

// Changes the routes until no single change makes them shorter.
Routes improve(const RouteCosts & costs, Routes routes)
{
  auto best = score(costs, routes);
  const auto try_routes = [&](Routes candidate) {
      const auto candidate_score = score(costs, candidate);
      if (!(candidate_score < best)) {
        return false;
      }
      routes = std::move(candidate);
      best = candidate_score;
      return true;
    };
  for (bool improved = true; improved; ) {
    improved = false;
    for (std::size_t r = 0; r < routes.size(); ++r) {
      for (std::size_t i = 0; i < routes[r].size(); ++i) {
        for (std::size_t j = i + 1; j <= routes[r].size(); ++j) {
          if (j - i > 1) {  // Turn a part of the route around
            auto turned = routes;
            std::reverse(turned[r].begin() + i, turned[r].begin() + j);
            improved = try_routes(std::move(turned)) || improved;
          }
          if (j - i <= kMaxChain) {  // Move a part to another place
            auto without = routes;
            without[r].erase(without[r].begin() + i, without[r].begin() + j);
            improved = try_routes(
              insert(costs, without, {routes[r].begin() + i, routes[r].begin() + j})) || improved;
          }
        }
      }
      for (std::size_t other = 0; other < r; ++other) {  // Swap parts between two routes
        for (std::size_t i = 0; i <= routes[r].size(); ++i) {
          for (std::size_t j = 0; j <= routes[other].size() && i <= routes[r].size(); ++j) {
            auto swapped = routes;  // All that is after these stops
            swapped[r].resize(i);
            swapped[other].resize(j);
            swapped[r].insert(swapped[r].end(), routes[other].begin() + j, routes[other].end());
            swapped[other].insert(swapped[other].end(), routes[r].begin() + i, routes[r].end());
            improved = try_routes(std::move(swapped)) || improved;
            if (i < routes[r].size() && j < routes[other].size()) {  // One stop
              auto exchanged = routes;
              const auto a = routes[r][i];
              const auto b = routes[other][j];
              std::erase(exchanged[r], a);
              std::erase(exchanged[other], b);
              exchanged = insert(costs, exchanged, {a});
              improved = try_routes(insert(costs, exchanged, {b})) || improved;
            }
          }
        }
      }
    }
  }
  return routes;
}

// Takes the stop and the closest ones to it out of the routes, and inserts them again.
Routes rebuild_around(const RouteCosts & costs, Routes routes, std::size_t stop)
{
  std::vector<std::size_t> group(costs.between.size());
  std::iota(group.begin(), group.end(), 0);
  const auto & distances = costs.between[stop];
  std::stable_sort(
    group.begin(), group.end(),
    [&](std::size_t a, std::size_t b) {return distances[a] < distances[b];});
  group.resize(std::min(group.size(), kGroup));
  for (auto & route : routes) {
    std::erase_if(
      route, [&](std::size_t s) {return std::find(group.begin(), group.end(), s) != group.end();});
  }
  std::reverse(group.begin(), group.end());
  for (const auto s : group) {
    routes = insert(costs, routes, {s});
  }
  return routes;
}

// Good routes, starting from the known ones and several simple ones.
Routes improved_routes(const RouteCosts & costs, std::size_t stops, const Routes & known)
{
  std::vector<double> distances(stops, kInfinity);  // To the closest robot
  for (const auto & from_robot : costs.from_robot) {
    for (std::size_t stop = 0; stop < stops; ++stop) {
      distances[stop] = std::min(distances[stop], from_robot[stop]);
    }
  }
  std::vector<std::size_t> order(stops);
  std::iota(order.begin(), order.end(), 0);
  const auto closer = [&](std::size_t a, std::size_t b) {return distances[a] < distances[b];};
  std::stable_sort(order.begin(), order.end(), closer);
  const auto complete = [&](Routes routes) {
      std::vector<bool> is_visited(stops, false);
      for (const auto & route : routes) {
        for (const auto stop : route) {
          is_visited[stop] = true;
        }
      }
      for (const auto stop : order) {
        if (!is_visited[stop]) {
          routes = insert(costs, routes, {stop});
        }
      }
      return improve(costs, std::move(routes));
    };
  const Routes nothing(costs.from_robot.size());
  Routes best = complete(known.empty() ? nothing : known);
  for (int start = 0; start < 2; ++start) {
    auto routes = complete(nothing);
    if (score(costs, routes) < score(costs, best)) {
      best = std::move(routes);
    }
    std::reverse(order.begin(), order.end());  // Then with the farthest first
  }
  for (bool improved = true; improved; ) {
    improved = false;
    for (std::size_t stop = 0; stop < stops; ++stop) {
      auto candidate = improve(costs, rebuild_around(costs, best, stop));
      if (score(costs, candidate) < score(costs, best)) {
        best = std::move(candidate);
        improved = true;
      }
    }
  }
  return best;
}
}  // namespace

Routes shortest_routes(const RouteCosts & costs, const Routes & known)
{
  const auto stops = costs.between.size();
  if (costs.from_robot.empty() || stops == 0) {
    return Routes(costs.from_robot.size());
  }
  return stops <= kMaxExact ? exact_routes(costs, stops) :
         improved_routes(costs, stops, known);
}

}  // namespace rrt_exploration
