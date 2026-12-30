# Tuning

The default parameters suit a small robot in a building. This page is about the few that you may want to change. [Nodes, topics and parameters](nodes.md) lists all of them.

## Change the parameters

Copy [config/exploration.yaml](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/config/exploration.yaml), change it, and pass it to the launch file:

```sh
ros2 launch rrt_exploration single_robot.launch.py params_file:=/path/to/my_exploration.yaml
```

Keep the sections of all the nodes, because the launch file needs them.

`map_frame` and `base_frame` are not in the file, because most robots do not need them. If you set one, add it to every section except `opencv_detector`:

```yaml
filter:
  ros__parameters:
    base_frame: base_footprint
```

## What to change

| You want | Change |
|---|---|
| The robot to finish an area before it leaves | Higher `hysteresis_gain` or `hysteresis_radius` (assigner) |
| The robot to drive less between goals | Lower `info_multiplier` (assigner) |
| The robot to prefer large unexplored areas, even far away | Higher `info_multiplier` (assigner) |
| Frontiers to be found faster in a large map | Higher `eta` or `rate` (detectors) |
| Small corners and narrow passages to be explored | Lower `eta` (detectors), lower `min_info_gain` (filter and assigner) |
| Small gaps in the map to be ignored | Higher `min_info_gain` (filter and assigner) |
| Frontiers close to walls to be ignored | Lower `costmap_clearing_threshold` (filter) |
| To give up on unreachable places for longer | Higher `blacklist_duration` or `blacklist_radius` (assigner) |
| To start by hand | `autostart: false` (assigner), then call the service `/assigner/enable` |

A few things to know:

- **`info_radius` of the assigner** should not be larger than the range of the lidar. The robot does not discover more than it can see.
- **`min_info_gain`** has a natural limit. A circle with the `info_radius` of the filter, 0.5 m, has an area of 0.79 m², and at a straight frontier only half of it is unexplored. With a value above 0.39 m², the filter drops frontiers like that, so increase `info_radius` too.
- **`seed`** makes the random numbers of the trees the same in every run. The robot does still not drive exactly the same way, because the timing of SLAM and Nav2 changes.

## Trees or OpenCV?

`detectors:=rrt` is the default. `detectors:=opencv` finds all the frontiers of the map once per second and has almost nothing to tune, but it has to process the whole map each time. `detectors:=rrt,opencv` runs both.
