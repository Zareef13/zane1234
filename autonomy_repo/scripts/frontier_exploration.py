#!/usr/bin/env python3
"""Frontier exploration for the Saving Christmas demo.

Picks the nearest reachable frontier (free cell next to unknown space, away
from obstacles) and sends it to the navigator on /cmd_nav.

Stop signs, pedestrians and Rudolph are handled by mission_manager.py; this
node only listens to its decisions:
    /pause_navigation  True  -> send no goals; the watchdog clock stops too
    /mission_complete  True  -> stop exploring for good

Safety nets for the arena:
    watchdog        drop a goal if the robot makes no progress, or takes too long
    blacklist reset retry old failed goals once everything else is used up
    look-around     turn 360 degrees in place before declaring the map explored
"""

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.signal import convolve2d
from asl_tb3_lib.grids import StochOccupancyGrid2D
from asl_tb3_msgs.msg import TurtleBotState
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool

TICK = 0.5          # seconds between exploration decisions


class FrontierExploration(Node):
    def __init__(self):
        super().__init__("frontier_exploration")

        # Frontier detection (unchanged defaults from the maze version).
        self.declare_parameter("window_size", 13)
        self.declare_parameter("unknown_ratio", 0.20)
        self.declare_parameter("free_ratio", 0.30)
        self.declare_parameter("min_goal_distance", 0.5)
        self.declare_parameter("blacklist_radius", 0.5)
        # Watchdog.
        self.declare_parameter("progress_distance", 0.15)
        self.declare_parameter("progress_timeout", 20.0)
        self.declare_parameter("goal_timeout", 90.0)
        self.declare_parameter("blacklist_reset_interval", 30.0)
        # Look-around when no frontiers are left.
        self.declare_parameter("look_around", True)
        self.declare_parameter("look_step_time", 6.0)      # 120 deg at om_max 0.4 rad/s takes ~5.2 s

        self.state = None
        self.occupancy = None
        self.paused = False
        self.mission_complete = False

        self.waiting_for_goal = False
        self.current_goal = None
        self.failed_goals = []
        self.last_blacklist_reset = -1e9

        # Watchdog counters; they only advance while not paused.
        self.goal_elapsed = 0.0
        self.since_progress = 0.0
        self.progress_xy = None

        # Look-around: list of headings still to visit, and time on the current one.
        self.looking = False
        self.look_headings = []
        self.look_elapsed = 0.0
        self.looked_since_last_goal = False
        self.reported_complete = False

        self.create_subscription(TurtleBotState, "/state", self.state_callback, 10)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.create_subscription(Bool, "/nav_success", self.nav_success_callback, 10)
        self.create_subscription(Bool, "/pause_navigation", self.pause_callback, 10)
        self.create_subscription(Bool, "/mission_complete", self.mission_complete_callback, 10)
        self.goal_pub = self.create_publisher(TurtleBotState, "/cmd_nav", 10)

        self.create_timer(TICK, self.tick)

    def param(self, name):
        return self.get_parameter(name).value

    # -------------------------------------------------------------- callbacks
    def state_callback(self, msg):
        self.state = msg

    def map_callback(self, msg):
        self.occupancy = StochOccupancyGrid2D(
            resolution=msg.info.resolution,
            size_xy=np.array([msg.info.width, msg.info.height]),
            origin_xy=np.array([msg.info.origin.position.x, msg.info.origin.position.y]),
            window_size=9,
            probs=msg.data,
        )

    def pause_callback(self, msg):
        if msg.data != self.paused:
            self.get_logger().info("Paused by mission manager" if msg.data else "Unpaused")
        self.paused = msg.data

    def mission_complete_callback(self, msg):
        if msg.data and not self.mission_complete:
            self.get_logger().info("Mission complete. Exploration stopped.")
        self.mission_complete = self.mission_complete or msg.data

    def nav_success_callback(self, msg):
        if not self.waiting_for_goal:
            return
        if msg.data:
            self.get_logger().info("Reached the goal")
            self.finish_goal(failed=False)
        elif self.paused:
            # Re-plans fail while stopped (e.g. a person in front of the lidar);
            # the navigator retries on resume, so don't give up on the goal.
            return
        else:
            self.get_logger().info("Navigation planning failed")
            self.finish_goal(failed=True)

    # ------------------------------------------------------------------- loop
    def tick(self):
        if self.mission_complete or self.paused:
            return
        if self.state is None or self.occupancy is None:
            return
        if self.goal_pub.get_subscription_count() == 0:
            return

        if self.waiting_for_goal:
            self.check_watchdog()
            if self.waiting_for_goal:
                return

        if self.looking:
            self.continue_look_around()
            return

        self.publish_frontier_goal()

    # --------------------------------------------------------------- watchdog
    def check_watchdog(self):
        xy = np.array([self.state.x, self.state.y])
        self.goal_elapsed += TICK
        self.since_progress += TICK
        if np.linalg.norm(xy - self.progress_xy) >= self.param("progress_distance"):
            self.progress_xy = xy
            self.since_progress = 0.0

        if self.since_progress >= self.param("progress_timeout"):
            reason = f"no progress for {self.since_progress:.0f} s"
        elif self.goal_elapsed >= self.param("goal_timeout"):
            reason = f"goal took over {self.goal_elapsed:.0f} s"
        else:
            return
        self.get_logger().warn(f"Dropping goal: {reason}")
        self.finish_goal(failed=True)

    def finish_goal(self, failed):
        if failed and self.current_goal is not None:
            self.failed_goals.append(self.current_goal.copy())
        self.current_goal = None
        self.waiting_for_goal = False

    # -------------------------------------------------------------- frontiers
    def explore(self):
        """Return the (x, y) of every frontier cell in the current map."""
        occupancy = self.occupancy
        window_size = int(self.param("window_size"))
        window_area = window_size ** 2
        kernel = np.ones((window_size, window_size))

        unknown = occupancy.probs == -1
        occupied = occupancy.probs >= 50
        unoccupied = (occupancy.probs >= 0) & (occupancy.probs < 50)

        unknown_counts = convolve2d(unknown.astype(int), kernel, mode="same")
        occupied_counts = convolve2d(occupied.astype(int), kernel, mode="same")
        unoccupied_counts = convolve2d(unoccupied.astype(int), kernel, mode="same")

        frontier = (
            (unknown_counts >= self.param("unknown_ratio") * window_area)
            & (occupied_counts == 0)
            & (unoccupied_counts >= self.param("free_ratio") * window_area)
            & unoccupied
        )

        rows, cols = np.where(frontier)
        grid_xy = np.column_stack((cols, rows))
        return occupancy.grid2state(grid_xy)

    def is_blacklisted(self, target):
        radius = self.param("blacklist_radius")
        return any(np.linalg.norm(target - failed) < radius for failed in self.failed_goals)

    def choose_goal(self, frontier_states, robot_xy):
        """Nearest frontier that is far enough, free, and not blacklisted.
        Returns (target or None, number skipped only because of the blacklist)."""
        distances = np.linalg.norm(frontier_states - robot_xy, axis=1)
        blacklisted = 0
        for index in np.argsort(distances):
            if distances[index] < self.param("min_goal_distance"):
                continue
            target = frontier_states[index]
            if not self.occupancy.is_free(target):
                continue
            if self.is_blacklisted(target):
                blacklisted += 1
                continue
            return target, blacklisted
        return None, blacklisted

    def publish_frontier_goal(self):
        robot_xy = np.array([self.state.x, self.state.y])
        frontier_states = self.explore()
        target = None
        blacklisted = 0
        if len(frontier_states) > 0:
            target, blacklisted = self.choose_goal(frontier_states, robot_xy)

        if target is None and blacklisted > 0:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_blacklist_reset >= self.param("blacklist_reset_interval"):
                self.get_logger().info(
                    f"Only blacklisted frontiers left; retrying {len(self.failed_goals)} old goals"
                )
                self.failed_goals.clear()
                self.last_blacklist_reset = now
                target, _ = self.choose_goal(frontier_states, robot_xy)

        if target is None:
            self.no_frontiers_left()
            return

        heading = np.arctan2(target[1] - robot_xy[1], target[0] - robot_xy[0])
        self.send_goal(target[0], target[1], heading)
        self.current_goal = target.copy()
        self.waiting_for_goal = True
        self.goal_elapsed = 0.0
        self.since_progress = 0.0
        self.progress_xy = robot_xy
        self.looked_since_last_goal = False
        self.reported_complete = False
        self.get_logger().info(f"Sent frontier goal: ({target[0]:.2f}, {target[1]:.2f})")

    def send_goal(self, x, y, theta):
        self.goal_pub.publish(TurtleBotState(x=float(x), y=float(y), theta=float(theta)))

    # ------------------------------------------------------------ look-around
    def no_frontiers_left(self):
        if self.param("look_around") and not self.looked_since_last_goal:
            self.get_logger().info("No frontiers left; looking around before finishing")
            theta = self.state.theta
            self.look_headings = [theta + k * 2.0 * np.pi / 3.0 for k in (1, 2, 3)]
            self.looking = True
            self.look_elapsed = self.param("look_step_time")    # send first step now
            self.looked_since_last_goal = True
            self.continue_look_around()
            return
        if not self.reported_complete:
            self.get_logger().info(
                "Exploration complete: no reachable frontiers. Will resume if the map grows."
            )
            self.reported_complete = True

    def continue_look_around(self):
        # The navigator turns in place for a goal at the robot's own position,
        # but reports no success for it, so each 120 degree step is timed.
        self.look_elapsed += TICK
        if self.look_elapsed < self.param("look_step_time"):
            return
        self.look_elapsed = 0.0
        if not self.look_headings:      # last turn has had its time
            self.looking = False
            return
        heading = self.look_headings.pop(0)
        wrapped = float(np.arctan2(np.sin(heading), np.cos(heading)))
        self.send_goal(self.state.x, self.state.y, wrapped)


def main():
    rclpy.init()
    node = FrontierExploration()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
