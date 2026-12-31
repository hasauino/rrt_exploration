# How it works

A **frontier** is a place where free space borders on unexplored space. Driving to one lets the robot see something new, and when there are none left that it can reach, the map is complete. This package keeps finding frontiers, and keeps sending each robot to the one that is most worth the drive.

```text
global_rrt_detector ─┐
                     ├─ detected_points ─> filter ─ filtered_points ─> assigner ─> Nav2
local_rrt_detector ──┘
```

The method is described in these papers. This version differs from them in some details, which are explained here.

- [Multi-robot Map Exploration Based on Multiple Rapidly-Exploring Randomized Trees](https://link.springer.com/article/10.1007/s42979-023-02193-2)
- [Autonomous robotic exploration based on multiple rapidly-exploring randomized trees](https://ieeexplore.ieee.org/document/8202319)

## 1. Detect frontiers

A Rapidly-Exploring Random Tree (RRT) grows through the free space of the map. Again and again, it:

1. picks a random point, up to `sampling_padding` outside the map
2. finds the node of the tree that is closest to it
3. grows a branch from there towards the point, at most `eta` long

If the branch hits an obstacle, it is dropped. If it reaches unexplored space, the last free point before that is published as a frontier. Otherwise its end becomes a new node. The nodes next to large uncovered areas are the closest ones to most random points, so the tree is drawn towards space that it has not covered yet.

When SLAM corrects the map, nodes that are no longer in free space are removed.

Two kinds of trees run together:

- The **global** tree starts at the robots and never stops growing. It finds frontiers anywhere in the map, also in corners that the robots passed.
- Each robot has a **local** tree, which starts again from the robot each time it finds a frontier. It is quick to find the ones nearby.

The trees find the frontiers little by little, and a robot can only plan with the ones that are known. So they grow fast: each detector tries 5000 branches per second (`rate`). To find the closest node quickly, the nodes are sorted into squares, and only the squares around the random point are searched.

The **OpenCV detector** is an alternative to the trees, for comparison. It looks for all the frontiers of the map at once, with image processing, and runs without the other detectors: `detectors:=opencv`.

## 2. Filter them

The detectors publish many points, often for the same frontier. Several times per second, the filter:

1. drops the points where a global costmap is above `costmap_clearing_threshold`, because they are too close to an obstacle
2. drops the ones with less than `min_info_gain` of unexplored space within `info_radius`, for example because a robot has been there since. The thin gaps that the rays of a lidar leave between them do not count
3. drops the ones that no robot should visit, see [below](#4-avoid-places-that-do-not-work)
4. leaves one point for each region: of the points that are closer than `cluster_bandwidth` to each other, the oldest one stays. Points with an obstacle between them are different regions

## 3. Assign them to robots

There are two strategies. Set the parameter `strategy` of the assigner to choose one. Both are repeated every second, also while the robots are driving.

### Market

For each robot and frontier, the assigner calculates a **revenue**, in meters:

```text
revenue = info_multiplier × gain − distance
```

- **gain** is the unexplored area within `info_radius` of the frontier, in square meters. Area that another robot is already going to discover does not count, which spreads the robots out.
- **distance** is the straight line from the robot to the frontier. Walls are not taken into account.

If the frontier is within `hysteresis_radius` of the robot or of its current goal, the gain is multiplied by `hysteresis_gain`. The robot then finishes the area it is in before it drives across the map.

For example, with the default parameters:

| Frontier | Distance | Gain | Revenue |
|---|---|---|---|
| A | 2 m | 1 m² | 3 × (1 × 2) − 2 = **4** |
| B | 5 m | 2 m² | 3 × 2 − 5 = **1** |

The robot goes to A, although there is more to discover at B.

The robots without a goal choose first. The best pair of robot and frontier is assigned, the gains are updated, and this repeats until no robot or no useful frontier is left. Then each robot that is already driving is checked: it gets a new goal if another frontier has become better than its current one, and is more than `min_goal_change` away from it.

### Route

The market looks at one frontier at a time, so a robot can leave a small region behind and has to come back for it later. The `route` strategy plans ahead: it looks for the shortest route through all the frontiers, which is the traveling salesman problem, and sends the robot to the first one. The route does not return to the start.

- **Distances** are the real ones around the walls, in the global costmaps of the robots. Unknown space counts double, because there may be an obstacle in it.
- **Several robots** share the frontiers so that the longest route is as short as possible, because exploration ends when the last robot is done.
- **The routes are optimal** for up to 12 frontiers. For more, they are usually less than 1% longer than the optimum. The same situation always gives the same routes.
- **A robot does not leave too early.** After it explored a frontier, it takes a moment until the new ones around it are known: SLAM has to publish the next map, and the detectors have to search it. Until then, but for at most 10 seconds, the robot only goes to frontiers within `hysteresis_radius`.
- **Frontiers without a known way** are visited last.

It works best if the map is updated often, and if all the frontiers are known: see [Tuning](tuning.md#market-or-route).

## 4. Avoid places that do not work

When a robot reaches a goal or fails to, it avoids frontiers within `blacklist_radius` of it for `blacklist_duration`. Reached goals are included because if the frontier is still there, going again would not help. The time doubles each time the same place comes up again, so an unreachable frontier does not keep exploration going forever. The assigner publishes the places that all the robots avoid on `avoided_places`, so that the filter can pick another point for the region.

Some problems say nothing about the frontier, so they do not count: Nav2 rejects the goal because it is not active, somebody cancels the goal, or the robot is inside an obstacle of its own costmap. The robot then waits 5 seconds before it gets a new goal.

## 5. Finish

Exploration is complete when all the robots are available and none of them has had a goal for `completion_delay` seconds. The assigner publishes this on `exploration_complete`, and goes on looking: if a new frontier appears, the robots continue.

## Use a part of it

The parts are only connected by topics, so you can replace each of them with your own node:

- **Your own detector:** publish `geometry_msgs/msg/PointStamped` on `detected_points`.
- **Your own assigner:** subscribe to `filtered_points`. Each strategy is one function without any ROS in it, in [assignment.cpp](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/src/assignment.cpp) and [route_assignment.cpp](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/src/route_assignment.cpp), which are a good place to start if you want to compare strategies.
