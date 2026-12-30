^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rrt_exploration
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Draw the trees transparent in RViz, so that they do not hide the map

2.0.0 (2026-12-30)
------------------
* Port to ROS 2, with Nav2 instead of ``move_base``
* Rewrite all nodes as C++ components
* Start exploring without points to click in RViz: the area follows from the map
* Support several robots without a map merging node, with any names
* Give new goals to robots that are already driving, and avoid places that a robot could not reach
* Publish when exploration is complete, and add a service to pause and continue
* Replace ``PointArray`` with ``geometry_msgs/msg/PoseArray``
* Add tests and documentation
* Contributors: Hassan Umari
