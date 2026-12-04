#!/usr/bin/env python3
"""Frontier exploration for the Saving Christmas demo.

Scores reachable viewpoints by predicted lidar gain and route length, and sends
the selected goal to the navigator on /cmd_nav.

Stop signs, pedestrians and Rudolph are handled by mission_manager.py; this
node only listens to its decisions:
    /pause_navigation  True  -> send no goals; the watchdog clock stops too
    /mission_complete  True  -> stop exploring for good

Safety nets for the arena:
    watchdog        drop a goal if the robot makes no progress, or takes too long
    blacklist reset retry old failed goals once everything else is used up
    look-around     turn 360 degrees in place before declaring the map explored
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.ndimage import binary_dilation, label
from scipy.signal import convolve2d
from asl_tb3_msgs.msg import TurtleBotState
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

from exploration_planning import enclosed_unknown, shortlist, visible_unknown_count
from navigation_grid import NavigationGrid

TICK = 0.5          # seconds between exploration decisions
OVERLAY_CLEARANCE_M = 0.12  # TurtleBot footprint and a small lidar map margin


class FrontierExploration(Node):
    def __init__(self):
        super().__init__("frontier_exploration")

        self.declare_parameter("window_size", 9)
        self.declare_parameter("clearance_window", 7)
        self.declare_parameter("unknown_ratio", 0.20)
        self.declare_parameter("free_ratio", 0.30)
        self.declare_parameter("min_goal_distance", 0.35)
        self.declare_parameter("gain_range", 1.5)
        self.declare_parameter("viewpoint_spacing", 0.28)
        self.declare_parameter("viewpoint_limit", 16)
        self.declare_parameter("blacklist_radius", 0.30)
        # Watchdog.
        self.declare_parameter("progress_distance", 0.15)
        self.declare_parameter("progress_timeout", 20.0)
        self.declare_parameter("goal_timeout", 90.0)
        self.declare_parameter("blacklist_reset_interval", 30.0)
        # Look-around when no frontiers are left.
        self.declare_parameter("look_around", True)
        self.declare_parameter("look_step_time", 6.0)      # 120 deg at om_max 0.4 rad/s takes ~5.2 s
        self.declare_parameter("frontier_settle_time", 3.0)
        self.declare_parameter("search_after_mapping", False)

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
        self.no_frontiers_since = None
        self.rudolph_found = False
        self.visited = []
        self.search_announced = False

        self.create_subscription(TurtleBotState, "/state", self.state_callback, 10)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.create_subscription(Bool, "/nav_success", self.nav_success_callback, 10)
        mission_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/pause_navigation", self.pause_callback, mission_qos)
        self.create_subscription(Bool, "/mission_complete", self.mission_complete_callback, mission_qos)
        self.create_subscription(Bool, "/rudolph_found", self.rudolph_callback, mission_qos)
        self.goal_pub = self.create_publisher(TurtleBotState, "/cmd_nav", 10)
        self.exploration_pub = self.create_publisher(Bool, "/exploration_complete", mission_qos)
        self.markers_pub = self.create_publisher(MarkerArray, "/exploration_markers", mission_qos)
        self.exploration_pub.publish(Bool(data=False))

        self.create_timer(TICK, self.tick)

    def param(self, name):
        return self.get_parameter(name).value

    # -------------------------------------------------------------- callbacks
    def state_callback(self, msg):
        self.state = msg

    def map_callback(self, msg):
        self.occupancy = NavigationGrid(msg, self.param("clearance_window"))

    def pause_callback(self, msg):
        if msg.data != self.paused:
            self.get_logger().info("Paused by mission manager" if msg.data else "Unpaused")
        self.paused = msg.data

    def mission_complete_callback(self, msg):
        if msg.data and not self.mission_complete:
            self.get_logger().info("Mission complete. Exploration stopped.")
        self.mission_complete = self.mission_complete or msg.data

    def rudolph_callback(self, msg):
        self.rudolph_found = self.rudolph_found or msg.data

    def nav_success_callback(self, msg):
        if not self.waiting_for_goal:
            return
        if msg.data:
            if np.linalg.norm(self.current_goal - [self.state.x, self.state.y]) > 0.15:
                return
            self.get_logger().info("Reached the goal")
            self.finish_goal(failed=False)
        elif self.paused:
            # A queued failure can arrive after a pause. The watchdog will
            # recover if the navigator has already dropped that goal.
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
        if self.param("search_after_mapping") and not self.rudolph_found:
            position = np.array([self.state.x, self.state.y])
            if not self.visited or np.linalg.norm(position - self.visited[-1]) >= 0.12:
                self.visited.append(position)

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
        self.send_goal(self.state.x, self.state.y, self.state.theta)

    def finish_goal(self, failed):
        if failed and self.current_goal is not None:
            self.failed_goals.append(self.current_goal.copy())
        self.current_goal = None
        self.waiting_for_goal = False

    # -------------------------------------------------------------- frontiers
    def explore(self, robot_xy):
        """Return reachable frontier positions and their distances through free cells."""
        occupancy = self.occupancy
        window_size = int(self.param("window_size"))
        window_area = window_size ** 2
        kernel = np.ones((window_size, window_size))

        unknown = occupancy.probs == -1
        unoccupied = (occupancy.probs >= 0) & (occupancy.probs < 50)

        unknown_counts = convolve2d(unknown.astype(int), kernel, mode="same")
        unoccupied_counts = convolve2d(unoccupied.astype(int), kernel, mode="same")
        # A viewpoint must approach the unknown through free cells, so a wall
        # between the robot and unmapped space cannot create a frontier by itself.
        boundary = unoccupied & binary_dilation(unknown)
        near_boundary = binary_dilation(boundary, iterations=max(1, window_size // 2), mask=unoccupied)
        travel = occupancy.travel_distances(robot_xy)

        frontier = (
            (unknown_counts >= self.param("unknown_ratio") * window_area)
            & (unoccupied_counts >= self.param("free_ratio") * window_area)
            & near_boundary
            & (travel >= 0)
        )

        rows, cols = np.where(frontier)
        grid_xy = np.column_stack((cols, rows))
        groups, _ = label(frontier, structure=np.ones((3, 3), dtype=int))
        return occupancy.grid2state(grid_xy), travel[rows, cols], travel, groups

    def is_blacklisted(self, target):
        radius = self.param("blacklist_radius")
        return any(np.linalg.norm(target - failed) < radius for failed in self.failed_goals)

    def choose_goal(self, frontier_states, travel, robot_xy, groups=None):
        """Return the selected target, blacklist count and optional lidar estimate."""
        distances = np.linalg.norm(frontier_states - robot_xy, axis=1)
        route_lengths = travel * self.occupancy.resolution
        viewpoint_costs = route_lengths + 0.18 * (self.occupancy.route_multiplier(frontier_states) - 1.0)
        blacklisted = 0
        candidates = []
        for index in np.lexsort((distances, viewpoint_costs)):
            if distances[index] < self.param("min_goal_distance"):
                continue
            target = frontier_states[index]
            if self.is_blacklisted(target):
                blacklisted += 1
                continue
            if groups is None:
                return target, blacklisted, None
            candidates.append(index)
        if not candidates:
            return None, blacklisted, None

        occupancy = self.occupancy
        cells = occupancy.state2grid(frontier_states[candidates])
        spacing = max(1, round(self.param("viewpoint_spacing") / occupancy.resolution))
        ray_range = max(1, round(self.param("gain_range") / occupancy.resolution))
        views = shortlist(cells, groups, spacing, max(1, self.param("viewpoint_limit")))
        best = None
        for view in views:
            index = candidates[view]
            gain = visible_unknown_count(occupancy.probs, cells[view], ray_range)
            route_m = route_lengths[index]
            score = np.log1p(gain) / (0.35 + viewpoint_costs[index])
            if best is None or (score, -route_m) > best[:2]:
                best = (score, -route_m, index, gain)
        _, neg_route, index, gain = best
        return frontier_states[index], blacklisted, (gain, -neg_route)

    def publish_frontier_goal(self):
        robot_xy = np.array([self.state.x, self.state.y])
        frontier_states, travel, routes, groups = self.explore(robot_xy)
        target, blacklisted, estimate = self.choose_goal(frontier_states, travel, robot_xy, groups)

        if target is None and self.param("search_after_mapping") and not self.rudolph_found:
            viewpoints, lengths = self.search_viewpoints(routes)
            target, blocked_views, estimate = self.choose_goal(viewpoints, lengths, robot_xy)
            blacklisted += blocked_views
            if target is not None and not self.search_announced:
                self.get_logger().info("Checking unvisited viewpoints for Rudolph")
                self.search_announced = True

        if target is None:
            if blacklisted == 0:
                self.no_frontiers_left(routes)
                return
            self.mark_exploration_incomplete()
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_blacklist_reset < self.param("blacklist_reset_interval"):
                return
            self.get_logger().info("Retrying temporarily blocked viewpoints")
            self.failed_goals.clear()
            self.last_blacklist_reset = now
            return

        self.send_goal(target[0], target[1], float("nan"))
        self.current_goal = target.copy()
        self.waiting_for_goal = True
        self.goal_elapsed = 0.0
        self.since_progress = 0.0
        self.progress_xy = robot_xy
        self.looked_since_last_goal = False
        self.mark_exploration_incomplete()
        self.publish_exploration_markers(routes, target)
        description = f"Sent frontier goal: ({target[0]:.2f}, {target[1]:.2f})"
        if estimate is not None:
            cells, route_m = estimate
            description += f" | route {route_m:.2f} m, {cells} predicted unseen cells"
        self.get_logger().info(description)

    def publish_exploration_markers(self, routes, target=None):
        occupancy = self.occupancy
        min_cells = math.ceil(0.02 / occupancy.resolution ** 2)
        enclosed, regions = enclosed_unknown(
            occupancy.probs,
            reachable=routes >= 0,
            clearance_cells=OVERLAY_CLEARANCE_M / occupancy.resolution,
            min_cells=min_cells,
        )
        stamp = self.get_clock().now().to_msg()
        islands = Marker()
        islands.header.frame_id = "map"
        islands.header.stamp = stamp
        islands.ns, islands.id = "enclosed_unknown", 0
        islands.type = Marker.CUBE_LIST
        islands.action = Marker.ADD if regions else Marker.DELETE
        islands.pose.orientation.w = 1.0
        islands.scale.x = islands.scale.y = occupancy.resolution
        islands.scale.z = 0.015
        islands.color.r, islands.color.g, islands.color.b, islands.color.a = 0.20, 0.35, 0.75, 0.4
        rows, cols = np.where(enclosed)
        centers = occupancy.grid2state(np.column_stack((cols, rows))) + 0.5 * occupancy.resolution
        islands.points = [
            Point(x=float(x), y=float(y), z=0.02)
            for x, y in centers
        ]
        view = Marker()
        view.header = islands.header
        view.ns, view.id = "selected_viewpoint", 0
        view.type = Marker.SPHERE
        view.action = Marker.ADD if target is not None else Marker.DELETE
        view.pose.orientation.w = 1.0
        view.scale.x = view.scale.y = view.scale.z = 0.12
        view.color.r, view.color.g, view.color.b, view.color.a = 1.0, 0.6, 0.05, 0.9
        if target is not None:
            view.pose.position = Point(x=float(target[0]), y=float(target[1]), z=0.08)
        self.markers_pub.publish(MarkerArray(markers=[islands, view]))
        return regions, int(np.count_nonzero(enclosed))

    def search_viewpoints(self, routes):
        """Find places the detector has not visited, even if lidar mapped them."""
        occupancy = self.occupancy
        height, width = routes.shape
        visited = np.zeros(routes.shape, dtype=bool)
        for x, y in occupancy.state2grid(np.asarray(self.visited).reshape(-1, 2)):
            if 0 <= x < width and 0 <= y < height:
                visited[y, x] = True
        steps = max(1, round(0.30 / occupancy.resolution))
        checked = binary_dilation(visited, iterations=steps, mask=occupancy.free)
        rows, cols = np.where((routes >= 0) & ~checked)
        return occupancy.grid2state(np.column_stack((cols, rows))), routes[rows, cols]

    def mark_exploration_incomplete(self):
        self.no_frontiers_since = None
        if self.reported_complete:
            self.reported_complete = False
            self.exploration_pub.publish(Bool(data=False))

    def send_goal(self, x, y, theta):
        self.goal_pub.publish(TurtleBotState(x=float(x), y=float(y), theta=float(theta)))

    # ------------------------------------------------------------ look-around
    def no_frontiers_left(self, routes):
        if self.param("look_around") and not self.looked_since_last_goal:
            self.get_logger().info("No frontiers left; looking around before finishing")
            theta = self.state.theta
            self.look_headings = [theta + k * 2.0 * np.pi / 3.0 for k in (1, 2, 3)]
            self.looking = True
            self.look_elapsed = self.param("look_step_time")    # send first step now
            self.looked_since_last_goal = True
            self.continue_look_around()
            return
        if self.reported_complete:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.no_frontiers_since is None:
            self.no_frontiers_since = now
        elif now - self.no_frontiers_since >= self.param("frontier_settle_time"):
            regions, enclosed = self.publish_exploration_markers(routes)
            other_unknown = np.count_nonzero(self.occupancy.probs < 0) - enclosed
            self.get_logger().info(
                "Exploration complete. No reachable frontiers remain. "
                f"{regions} enclosed unknown regions ({enclosed} cells), "
                f"{other_unknown} other unknown cells remain."
            )
            self.reported_complete = True
            self.exploration_pub.publish(Bool(data=True))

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
