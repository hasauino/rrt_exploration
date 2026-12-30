"""Robots with SLAM and Nav2, as far as rrt_exploration can tell."""

import math
import threading
import time

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

RESOLUTION = 0.1
SPEED = 4.0  # m/s
VIEW = 2.0  # The robots see everything this close, even through walls


def make_world():
    """Two rooms of 6 m x 8 m with a door between them. The origin is the bottom left corner."""
    world = np.zeros((80, 120), dtype=np.int8)
    world[[0, 1, -2, -1], :] = 100
    world[:, [0, 1, -2, -1]] = 100
    world[:, 59:61] = 100
    world[34:46, 59:61] = 0
    return world


class FakeRobot:
    """A robot that builds its own map, which starts at its start pose, and drives to its goals."""

    def __init__(self, node, name, start):
        self.node, self.name, self.start = node, name, start
        self.position = start  # In the world
        self.goals = []  # In the world
        self.goals_outside_map = 0
        self.current = None
        self.seen = np.zeros_like(node.world, dtype=bool)
        self.look()
        prefix = name + '/' if name else ''
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = node.create_publisher(OccupancyGrid, prefix + 'map', latched)
        self.costmap_pub = node.create_publisher(
            OccupancyGrid, prefix + 'global_costmap/costmap', latched)
        self.tf_pub = node.create_publisher(TFMessage, prefix + 'tf' if name else '/tf', 100)
        group = ReentrantCallbackGroup()
        self.server = ActionServer(
            node, NavigateToPose, prefix + 'navigate_to_pose', self.drive, callback_group=group)
        node.create_timer(0.05, self.publish_pose, callback_group=group)
        node.create_timer(0.25, self.publish_maps, callback_group=group)

    def look(self):
        """Discover what is around the robot."""
        rows, cols = np.indices(self.seen.shape)
        x, y = (cols + 0.5) * RESOLUTION, (rows + 0.5) * RESOLUTION
        self.seen |= np.hypot(x - self.position[0], y - self.position[1]) < VIEW

    def publish_pose(self):
        """Publish the pose in the map, whose origin is the start."""
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x = self.position[0] - self.start[0]
        t.transform.translation.y = self.position[1] - self.start[1]
        t.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def bounds(self):
        """Return the first and last seen row and column."""
        rows, cols = np.nonzero(self.seen)
        return rows.min(), rows.max(), cols.min(), cols.max()

    def publish_maps(self):
        """Publish what was seen, cropped as slam_toolbox does."""
        top, bottom, left, right = self.bounds()
        grid = np.where(self.seen, self.node.world, -1)[top:bottom + 1, left:right + 1]
        msg = OccupancyGrid()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = RESOLUTION
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x = left * RESOLUTION - self.start[0]
        msg.info.origin.position.y = top * RESOLUTION - self.start[1]
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.astype(np.int8).flatten().tolist()
        self.map_pub.publish(msg)
        self.costmap_pub.publish(msg)

    def drive(self, handle):
        """Drive straight to the goal, unless another goal arrives."""
        self.current = handle
        pose = handle.request.pose
        assert pose.header.frame_id == 'map'
        goal = (pose.pose.position.x + self.start[0], pose.pose.position.y + self.start[1])
        self.goals.append(goal)
        top, bottom, left, right = self.bounds()
        if not (left <= goal[0] / RESOLUTION <= right + 1 and
                top <= goal[1] / RESOLUTION <= bottom + 1):
            self.goals_outside_map += 1
        while self.current is handle:
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            dx, dy = goal[0] - self.position[0], goal[1] - self.position[1]
            step, left_to_go = SPEED * 0.05, math.hypot(dx, dy)
            if left_to_go <= step:
                handle.succeed()
                return NavigateToPose.Result()
            self.position = (self.position[0] + dx / left_to_go * step,
                             self.position[1] + dy / left_to_go * step)
            self.look()
            time.sleep(0.05)
        handle.abort()
        return NavigateToPose.Result()


class FakeTeam(Node):
    """All the robots. Runs in the background until it is stopped."""

    def __init__(self, robots):
        """Robots are given as {name: (x, y)}, with their start in the world."""
        super().__init__('fake_team')
        self.world = make_world()
        self.robots = [FakeRobot(self, name, start) for name, start in robots.items()]
        self.executor_ = MultiThreadedExecutor(8)
        self.executor_.add_node(self)
        self.thread = threading.Thread(target=self.executor_.spin, daemon=True)
        self.thread.start()

    def explored(self):
        """Return how much of the free space the robots saw together, from 0 to 1."""
        seen = np.any([robot.seen for robot in self.robots], axis=0)
        free = self.world == 0
        return (seen & free).sum() / free.sum()

    def stop(self):
        """Stop all the robots."""
        self.executor_.shutdown()
        self.thread.join()
        self.destroy_node()
