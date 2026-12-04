#!/usr/bin/env python3
from heapq import heappop, heappush

import rclpy # ROS2 client library
import numpy as np
from asl_tb3_lib.navigation import BaseNavigator, NavMode, TrajectoryPlan
from asl_tb3_lib.math_utils import wrap_angle
from asl_tb3_msgs.msg import TurtleBotState, TurtleBotControl
from scipy.interpolate import splrep
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
import typing as T
from std_msgs.msg import Bool, String

from mission_rules import CELEBRATING
from asl_tb3_lib.tf_utils import quaternion_to_yaw
from navigation_grid import GRID_STEPS, NavigationGrid
from scan_guard import limit_motion




class AStar(object):
    """Represents a motion planning problem to be solved using A*"""

    def __init__(self, statespace_lo, statespace_hi, x_init, x_goal, occupancy, resolution=1):
        self.statespace_lo = statespace_lo         # state space lower bound (e.g., [-5, -5])
        self.statespace_hi = statespace_hi         # state space upper bound (e.g., [5, 5])
        self.occupancy = occupancy                 # occupancy grid (a DetOccupancyGrid2D object)
        self.resolution = resolution               # resolution of the discretization of state space (cell/m)
        self.x_offset = statespace_lo
        self.x_init = self.snap_to_grid(x_init)    # initial state
        self.x_goal = self.snap_to_grid(x_goal)    # goal state

        self.came_from = {}
        self.path = None

    def is_free(self, x):
        """
        Checks if a give state x is free, meaning it is inside the bounds of the map and
        is not inside any obstacle.
        Inputs:
            x: state tuple
        Output:
            Boolean True/False
        Hint: self.occupancy is a DetOccupancyGrid2D object, take a look at its methods for what might be
              useful here
        """
        ########## Code starts here ##########
        xVal, yVal = x
        if (self.statespace_lo[0] <= xVal < self.statespace_hi[0]
            and self.statespace_lo[1] <= yVal < self.statespace_hi[1] and 
            self.occupancy.is_free(np.array(x))):
            return True
        else:
            return False

            
        
        ########## Code ends here ##########

    def distance(self, x1, x2):
        """
        Computes the Euclidean distance between two states.
        Inputs:
            x1: First state tuple
            x2: Second state tuple
        Output:
            Float Euclidean distance

        HINT: This should take one line. Tuples can be converted to numpy arrays using np.array().
        """
        ########## Code starts here ##########
        xval1, yval1 = x1
        xval2, yval2 = x2
        return np.sqrt((xval1 - xval2) ** 2 + (yval1 - yval2) ** 2)
        ########## Code ends here ##########

    def snap_to_grid(self, x):
        """ Returns the closest point on a discrete state grid
        Input:
            x: tuple state
        Output:
            A tuple that represents the closest point to x on the discrete state grid
        """
        return (
            self.resolution * round((x[0] - self.x_offset[0]) / self.resolution) + self.x_offset[0],
            self.resolution * round((x[1] - self.x_offset[1]) / self.resolution) + self.x_offset[1],
        )

    def get_neighbors(self, x):
        """
        Gets the FREE neighbor states of a given state x. Assumes a motion model
        where we can move up, down, left, right, or along the diagonals by an
        amount equal to self.resolution.
        Input:
            x: tuple state
        Ouput:
            List of neighbors that are free, as a list of TUPLES

        HINTS: Use self.is_free to check whether a given state is indeed free.
               Use self.snap_to_grid (see above) to ensure that the neighbors
               you compute are actually on the discrete grid, i.e., if you were
               to compute neighbors by adding/subtracting self.resolution from x,
               numerical errors could creep in over the course of many additions
               and cause grid point equality checks to fail. To remedy this, you
               should make sure that every neighbor is snapped to the grid as it
               is computed.
        """
        neighbors = []
        xVal, yVal = x
        for dx, dy, _ in GRID_STEPS:
            nx = xVal + dx * self.resolution
            ny = yVal + dy * self.resolution
            point = self.snap_to_grid((nx, ny))
            if dx and dy and not (
                self.is_free(self.snap_to_grid((nx, yVal)))
                and self.is_free(self.snap_to_grid((xVal, ny)))
            ):
                continue
            if self.is_free(point):
                neighbors.append(point)
        return neighbors

    def reconstruct_path(self):
        """
        Use the came_from map to reconstruct a path from the initial location to
        the goal location
        Output:
            A list of tuples, which is a list of the states that go from start to goal
        """
        path = [self.x_goal]
        current = path[-1]
        while current != self.x_init:
            path.append(self.came_from[current])
            current = path[-1]
        return list(reversed(path))


    def solve(self):
        """Store the A* path and return whether a route was found."""
        if not self.is_free(self.x_goal):
            return False
        closed = set()
        cost_to_arrive = {self.x_init: 0.0}
        queue = [(self.distance(self.x_init, self.x_goal), self.x_init)]
        while queue:
            _, x_curr = heappop(queue)
            if x_curr in closed:
                continue
            if x_curr == self.x_goal:
                self.path = self.reconstruct_path()
                return True
            closed.add(x_curr)
            current_multiplier = self.occupancy.route_multiplier(x_curr)
            for neighbor in self.get_neighbors(x_curr):
                if neighbor in closed:
                    continue
                multiplier = (current_multiplier + self.occupancy.route_multiplier(neighbor)) / 2
                cost = cost_to_arrive[x_curr] + multiplier * self.distance(x_curr, neighbor)
                if cost >= cost_to_arrive.get(neighbor, float("inf")):
                    continue
                self.came_from[neighbor] = x_curr
                cost_to_arrive[neighbor] = cost
                heappush(queue, (cost + self.distance(neighbor, self.x_goal), neighbor))
        return False


class Navigator(BaseNavigator):
    def __init__(self) -> None:
        super().__init__("Navigator")
        self.kp = 2.0
        self.track_index = 0
        self.recovering_path = False
        self.declare_parameter("lookahead_distance", 0.23)
        self.paused = False
        self.resume_goal = None
        self.declare_parameter("clearance_window", 7)
        self.declare_parameter("celebration_duration", 0.0)
        self.celebration_started = None
        self.lidar_guard = self.declare_parameter("lidar_guard", False).value
        self.declare_parameter("lidar_clearance", 0.17)
        self.scan_time = None
        self.scan_points = None
        self.guard_blocked_since = None
        self.backoff_started = None
        self.backoff_position = None
        self.last_backoff = None
        self.scan_can_reverse = False
        if self.lidar_guard:
            self.scan_tf = Buffer()
            self.scan_tf_listener = TransformListener(self.scan_tf, self)
            self.create_subscription(LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data)

        mission_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pause_sub = self.create_subscription(
            Bool,
            "/pause_navigation",
            self.pause_callback,
            mission_qos,
        )

        self.create_subscription(String, "/mission_state", self.mission_state_callback, mission_qos)
        self.mission_complete = False
        self.create_subscription(
            Bool,
            "/mission_complete",
            self.mission_complete_callback,
            mission_qos,
        )

    def mission_state_callback(self, msg):
        if msg.data == CELEBRATING:
            if self.celebration_started is None:
                self.celebration_started = self.get_clock().now()
        elif self.celebration_started is not None:
            self.celebration_started = None
            self.stop()

    def mission_complete_callback(self, msg):
        if msg.data and not self.mission_complete:
            self.mission_complete = True
            self.resume_goal = None
            self.stop()

    def replan(self, goal, *, recovering=False):
        self.backoff_started = None
        if self.mission_complete:
            return
        if self.paused or self.state is None or self.occupancy is None:
            self.resume_goal = goal
            return
        self.resume_goal = None
        self.goal = goal
        self.plan = None
        self.track_index = 0
        self.recovering_path = recovering
        self.guard_blocked_since = None
        if self.near_goal():
            self.arrive()
            return

        self.stop()
        self.plan = self.compute_trajectory_plan(
            self.state, goal, self.occupancy,
            self.get_parameter("plan_resolution").value,
            self.get_parameter("plan_horizon").value,
        )
        self.is_planned = self.plan is not None
        if self.plan is None:
            self.switch_mode(NavMode.IDLE)
            self.nav_success_pub.publish(Bool(data=False))
            return

        self.get_logger().info(f"Replanned to ({goal.x:.2f}, {goal.y:.2f})")
        self.publish_planned_path()
        self.publish_smooth_path()
        self.switch_mode(NavMode.TRACK)

    def arrive(self):
        # A frontier requests a position. Manual pose goals can also request a yaw.
        self.is_planned = bool(np.isfinite(self.goal.theta))
        self.switch_mode(NavMode.PARK if self.is_planned else NavMode.IDLE)
        self.nav_success_pub.publish(Bool(data=True))

    def map_callback(self, msg):
        self.occupancy = NavigationGrid(msg, self.get_parameter("clearance_window").value)
        if (self.paused or self.mission_complete or self.backoff_started is not None
                or not self.is_planned or self.plan is None):
            return
        if not all(self.occupancy.is_free(point) for point in self.plan.path[self.track_index + 1:]):
            self.replan(self.goal)

    def scan_callback(self, msg):
        try:
            tf = self.scan_tf.lookup_transform("base_footprint", msg.header.frame_id, Time()).transform
        except TransformException:
            return
        distances = np.asarray(msg.ranges)
        valid = np.isfinite(distances) & (distances >= msg.range_min) & (distances <= msg.range_max)
        angles = msg.angle_min + np.flatnonzero(valid) * msg.angle_increment + quaternion_to_yaw(tf.rotation)
        self.scan_points = np.column_stack((
            distances[valid] * np.cos(angles) + tf.translation.x,
            distances[valid] * np.sin(angles) + tf.translation.y,
        ))
        self.scan_time = self.get_clock().now()
        scan_angles = (msg.angle_min + np.arange(len(distances)) * msg.angle_increment
                       + quaternion_to_yaw(tf.rotation))
        rear = np.cos(scan_angles) < -0.7
        usable = valid | np.isposinf(distances)
        self.scan_can_reverse = (
            abs(msg.angle_increment) * len(msg.ranges) >= 5.5 and np.count_nonzero(valid) >= 8
            and np.count_nonzero(rear) >= 8 and np.all(usable[rear])
        )

    def finish_blocked_route(self):
        self.backoff_started = None
        self.guard_blocked_since = None
        self.is_planned = False
        self.switch_mode(NavMode.IDLE)
        self.nav_success_pub.publish(Bool(data=False))

    def backoff_control(self):
        """One bounded, scan-checked retreat; never reverse during a mission hold."""
        now = self.get_clock().now()
        elapsed = (now - self.backoff_started).nanoseconds * 1e-9
        distance = np.linalg.norm(np.array([self.state.x, self.state.y]) - self.backoff_position)
        if (self.paused or self.mission_complete or not self.scan_can_reverse
                or self.scan_time is None or (now-self.scan_time).nanoseconds > 700_000_000
                or elapsed < 0 or elapsed >= 1.5 or distance >= .06):
            self.finish_blocked_route()
            return TurtleBotControl()
        speed, _ = limit_motion(self.scan_points, -.04, 0.,
                                self.get_parameter("lidar_clearance").value)
        if speed >= -.015:
            self.finish_blocked_route()
            return TurtleBotControl()
        return TurtleBotControl(v=float(speed), omega=0.)

    def guard_motion(self, speed, omega):
        """Check the stopping arc against the latest scan."""
        speed = min(speed, self.v_max)
        if not self.lidar_guard:
            return TurtleBotControl(v=float(speed), omega=float(omega))
        now = self.get_clock().now()
        if self.scan_time is None or (now - self.scan_time).nanoseconds > 700_000_000:
            self.get_logger().warn("Waiting for a fresh scan before driving", throttle_duration_sec=3.0)
            return TurtleBotControl()
        limited_speed, limited_omega = limit_motion(
            self.scan_points, speed, omega, self.get_parameter("lidar_clearance").value
        )
        blocked = (
            (speed >= 0.03 and limited_speed == 0.0)
            or (speed == 0.0 and abs(omega) >= 0.05 and limited_omega == 0.0)
        )
        if blocked and not self.paused and self.mode == NavMode.TRACK:
            if self.guard_blocked_since is None:
                self.guard_blocked_since = now
            elif (now - self.guard_blocked_since).nanoseconds >= 2_500_000_000:
                cooldown_done = (self.last_backoff is None or
                                 (now-self.last_backoff).nanoseconds >= 30_000_000_000)
                if self.scan_can_reverse and cooldown_done:
                    self.get_logger().warn("Route blocked. Checking a short retreat before replanning.")
                    self.backoff_started = self.last_backoff = now
                    self.backoff_position = np.array([self.state.x, self.state.y])
                else:
                    self.finish_blocked_route()
                return TurtleBotControl()
        else:
            self.guard_blocked_since = None
        return TurtleBotControl(v=float(limited_speed), omega=float(limited_omega))

    def state_callback(self, msg):
        super().state_callback(msg)
        if not self.paused and self.occupancy is not None and self.resume_goal is not None:
            self.replan(self.resume_goal)

    def pause_callback(self, msg):
        if msg.data:
            self.backoff_started = None
            if not self.paused:
                if self.is_planned:
                    self.resume_goal = self.goal
                self.paused = True
                self.stop()

        elif self.paused:
            self.paused = False

            if self.resume_goal is not None:
                self.replan(self.resume_goal)

    def can_compute_control(self):
        if self.paused or self.mission_complete or self.celebration_started is not None:
            return True

        return super().can_compute_control()

    def compute_control(self):
        if self.mission_complete:
            self.backoff_started = None
            return TurtleBotControl()
        if self.celebration_started is not None:
            duration = self.get_parameter("celebration_duration").value
            elapsed = (self.get_clock().now() - self.celebration_started).nanoseconds * 1e-9
            if self.paused and 0.0 <= elapsed < duration:
                phase = elapsed / duration
                direction = -1.0 if 0.25 <= phase < 0.75 else 1.0
                return self.guard_motion(0.0, direction * min(0.4, self.om_max))
            return TurtleBotControl()
        if self.paused:
            return TurtleBotControl()
        if self.backoff_started is not None:
            return self.backoff_control()
        if self.mode == NavMode.TRACK:
            if self.near_goal():
                self.arrive()
            else:
                return self.follow_path()
        return super().compute_control()

    def compute_trajectory_tracking_control(self, state, plan, t):
        return self.follow_path()

    def compute_heading_control(self, state: TurtleBotState, goal: TurtleBotState) -> TurtleBotControl:
        error = wrap_angle(goal.theta - state.theta)
        return self.guard_motion(0.0, float(np.clip(self.kp * error, -self.om_max, self.om_max)))

    def follow_path(self):
        """Steer toward a collision-checked waypoint ahead of the measured pose."""
        position = np.array([self.state.x, self.state.y])
        path = self.plan.path
        lookahead = self.get_parameter("lookahead_distance").value
        distances = np.linalg.norm(path - position, axis=1)
        # Advance even when steering cuts a corner and misses a waypoint's center.
        while (
            self.track_index < len(path) - 1
            and distances[self.track_index + 1] < distances[self.track_index]
            and self.occupancy.segment_is_free(position, path[self.track_index + 1])
        ):
            self.track_index += 1

        target = None
        for index in range(self.track_index, len(path)):
            if distances[index] > lookahead and target is not None:
                break
            # A* can escape an inflated start cell. Do not steer back into its
            # snapped center: the scan guard may correctly refuse that motion.
            if not self.occupancy.is_free(path[index]):
                continue
            if not self.occupancy.segment_is_free(position, path[index]):
                break
            target = path[index]

        if target is None or np.linalg.norm(target - position) < 0.015:
            if self.recovering_path:
                self.get_logger().warn("No reachable waypoint after replanning")
                self.is_planned = False
                self.switch_mode(NavMode.IDLE)
                self.nav_success_pub.publish(Bool(data=False))
            else:
                self.get_logger().info("Replanning because the next waypoint is blocked")
                self.replan(self.goal, recovering=True)
            return TurtleBotControl()

        self.recovering_path = False
        delta = target - position
        error = wrap_angle(np.arctan2(delta[1], delta[0]) - self.state.theta)
        speed_factor = float(np.clip((1.2 - abs(error)) / 0.9, 0.0, 1.0))
        speed = min(0.15, float(np.linalg.norm(delta))) * speed_factor
        return self.guard_motion(speed, float(np.clip(self.kp * error, -self.om_max, self.om_max)))

    def compute_trajectory_plan(self,
        state: TurtleBotState,
        goal: TurtleBotState,
        occupancy: NavigationGrid,
        resolution: float,
        horizon: float,
    ) -> T.Optional[TrajectoryPlan]:
        """Build an A* path and its piecewise-linear representation for RViz.

        Args:
            state (TurtleBotState): state
            goal (TurtleBotState): goal
            occupancy (StochOccupancyGrid2D): occupancy
            resolution (float): resolution
            horizon (float): horizon

        Returns:
            T.Optional[TrajectoryPlan]:
        """
        x_init = (state.x, state.y)
        x_goal = (goal.x, goal.y)
        statespace_lo = occupancy.origin_xy
        statespace_hi = occupancy.origin_xy + occupancy.size_xy * occupancy.resolution

        astar = AStar(
            statespace_lo,
            statespace_hi,
            x_init,
            x_goal,
            occupancy,
            min(resolution, occupancy.resolution))

        if not astar.solve() or len(astar.path) < 2:
            self.get_logger().warn(
                f"A* found no path to ({goal.x:.2f}, {goal.y:.2f}) in known free space"
            )
            return None
        path = self.shorten_path(np.asarray(astar.path), occupancy)
        segment_lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
        ts = np.r_[0.0, np.cumsum(segment_lengths / 0.15)]
        return TrajectoryPlan(
            path=path,
            path_x_spline=splrep(ts, path[:, 0], k=1),
            path_y_spline=splrep(ts, path[:, 1], k=1),
            duration=ts[-1],
        )

    @staticmethod
    def shorten_path(path, occupancy):
        """Remove unnecessary turns while preserving the route's clearance preference."""
        multipliers = occupancy.route_multiplier(path)
        lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
        costs = np.r_[0.0, np.cumsum(lengths * (multipliers[:-1] + multipliers[1:]) / 2)]
        sections = [path[:1]]
        start = 0
        while start < len(path) - 1:
            end = start + 1
            while (
                end + 1 < len(path)
                # Preserve the first cardinal escape step from an inflated
                # start. Smoothing it diagonally can block the real (unsnapped)
                # pose's connection to every later waypoint.
                and occupancy.is_free(path[start])
                and occupancy.segment_is_free(path[start], path[end + 1])
                and occupancy.shortcut_cost(path[start], path[end + 1])
                <= costs[end + 1] - costs[start] + 0.15 * occupancy.resolution
            ):
                end += 1
            count = max(1, int(np.ceil(np.linalg.norm(path[end] - path[start]) / occupancy.resolution)))
            sections.append(np.linspace(path[start], path[end], count + 1)[1:])
            start = end
        return np.concatenate(sections)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

