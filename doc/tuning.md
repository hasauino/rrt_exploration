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
| The robot to finish an area before it leaves (`market`) | Higher `hysteresis_gain` or `hysteresis_radius` (assigner) |
| The robot to drive less between goals (`market`) | Lower `info_multiplier` (assigner) |
| The robot to prefer large unexplored areas, even far away (`market`) | Higher `info_multiplier` (assigner) |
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

## Market or route?

[How it works](how_it_works.md#3-assign-them-to-robots) explains the two strategies. We compared them in simulation with one robot and the worlds of [rrt_exploration_tutorials](https://github.com/hasauino/rrt_exploration_tutorials):

| World | `strategy` | `rate` of the detectors | Runs | Average time | Average distance |
|---|---|---|---|---|---|
| `large_house` | `route` | 5000 | 1 | **587 s** | 166 m |
| `large_house` | `market` | 5000 | 1 | 762 s | 237 m |
| `large_house` | `route` | 100 | 1 | 852 s | 249 m |
| `large_house` | `market` | 100 | 5 | 760 s | 237 m |

One run is only a hint, because the times vary: the five runs with `market` took between 574 and 970 seconds.

- **Use `route` in large places.** In the small world `house` it made little difference.
- **`route` needs to know the frontiers,** because it plans ahead. Do not lower the `rate` of the detectors much. Also let SLAM update the map often: slam_toolbox does it every 5 seconds by default, and our simulations set `map_update_interval` to 1 second.

## Trees or OpenCV?

`detectors:=rrt` grows the trees and is the default. `detectors:=opencv` searches the whole map once per second instead, and is there to compare with them. It has almost nothing to tune, but misses some frontiers near obstacles.
