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

| World | `strategy` | `detectors` | Runs | Average time | Slowest | Average distance |
|---|---|---|---|---|---|---|
| `large_house` | `route` | `rrt,opencv` | 5 | **619 s** | 656 s | 179 m |
| `large_house` | `route` | `rrt` | 2 | 754 s | 874 s | 222 m |
| `large_house` | `market` | `rrt` | 5 | 760 s | 970 s | 237 m |
| `large_house` | `market` | `rrt,opencv` | 3 | over 884 s | over 1192 s | 275 m |
| `house` | `route` | `rrt,opencv` | 3 | 248 s | 268 s | 70 m |
| `house` | `market` | `rrt` | 3 | 251 s | 286 s | 71 m |

- **Use `route` with both detectors in large places.** Its times also vary less.
- **In a small place** it makes little difference.
- **`route` needs to know the frontiers.** It plans ahead, so it is not better than `market` with the trees alone. Also let SLAM update the map often: slam_toolbox does it every 5 seconds by default, and our simulations set `map_update_interval` to 1 second.

## Trees or OpenCV?

`detectors:=rrt,opencv` runs both and is the default. `detectors:=rrt` only grows the trees, and `detectors:=opencv` only searches the whole map once per second. It has almost nothing to tune, but misses some frontiers near obstacles.
