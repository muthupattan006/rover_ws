#!/usr/bin/env python3
"""
CAC 2027 Autonomous Roaming & Full-Autonomy Cycle Mission Node.

Compliant with the official CAC 2027 rulebook (`new_PS_CAC_(2).pdf`):
  - `mode:=roam`      : Continuous autonomous waypoint roaming inside the
                        9.0 m x 5.0 m sand arena while avoiding boulders,
                        craters, and virtual wall keepouts.
  - `mode:=cac_cycle` : Hands-free autonomy cycle:
                          1. STARTING_TAG_LOCK              (initial ArUco/AprilTag lock in Starting Zone)
                          2. SLALOM_TO_EXCAVATION           (avoid boulders + craters -> Excavation Zone)
                          3. EXCAVATION_DWELL               (acquire sand in Excavation Zone ONLY)
                          4. RETURN_DIRECT_TO_CONSTRUCTION  (straight across Obstacle Zone directly into
                                                             Construction Zone y <= -3.50, avoiding all
                                                             boulders AND craters on the return leg!)
                          5. BERM_APPROACH                  (align at Berm edge [1.00, -3.72] inside Construction)
                          6. DUMP_DWELL                     (deposit sand inside 1.25 m x 0.90 m Berm target)
                          7. COMPLETE                       (set num_cycles:=2 for 600 pt Full Autonomy!)
"""

import math
import time
from typing import List, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from std_msgs.msg import Bool, String


def make_pose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = math.sin(yaw * 0.5)
    pose.pose.orientation.w = math.cos(yaw * 0.5)
    return pose


class MissionMonitor(Node):
    def __init__(self) -> None:
        super().__init__('cac_mission_monitor')

        self.declare_parameter('mode', 'roam')
        self.declare_parameter('tag_lock_timeout_s', 12.0)
        self.declare_parameter('excavation_dwell_s', 5.0)
        self.declare_parameter('dump_dwell_s', 4.0)
        self.declare_parameter('num_cycles', 1)     # 1 cycle = 450 pts, 2+ cycles = 600 pts
        self.declare_parameter('roam_loops', 0)     # 0 = infinite loop
        self.declare_parameter('goal_timeout_s', 90.0)

        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.tag_lock_timeout_s = float(self.get_parameter('tag_lock_timeout_s').value)
        self.excavation_dwell_s = float(self.get_parameter('excavation_dwell_s').value)
        self.dump_dwell_s = float(self.get_parameter('dump_dwell_s').value)
        self.num_cycles = max(1, int(self.get_parameter('num_cycles').value))
        self.roam_loops = int(self.get_parameter('roam_loops').value)
        self.goal_timeout_s = float(self.get_parameter('goal_timeout_s').value)

        self.tag_locked = False
        self.create_subscription(Bool, '/apriltag/locked', self._tag_cb, 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)

    def _tag_cb(self, msg: Bool) -> None:
        self.tag_locked = bool(msg.data)

    def set_state(self, state: str) -> None:
        self.get_logger().info(f'[MISSION STATE] {state}')
        self.pub_state.publish(String(data=state))


def navigate_with_timeout(
    navigator: BasicNavigator,
    monitor: MissionMonitor,
    goal: PoseStamped,
    label: str,
    timeout_s: float,
) -> bool:
    monitor.get_logger().info(
        f'Navigating to {label}: ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})'
    )
    navigator.goToPose(goal)
    start = time.monotonic()

    while not navigator.isTaskComplete():
        rclpy.spin_once(monitor, timeout_sec=0.1)
        if (time.monotonic() - start) > timeout_s:
            monitor.get_logger().warn(f'Timeout ({timeout_s:.0f}s) reaching {label}; canceling.')
            navigator.cancelTask()
            return False

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        monitor.get_logger().info(f'Reached {label} successfully!')
        return True
    monitor.get_logger().warn(f'Goal {label} ended with status: {result}')
    return False


def dwell(monitor: MissionMonitor, seconds: float) -> None:
    end_t = time.monotonic() + max(0.0, seconds)
    while rclpy.ok() and time.monotonic() < end_t:
        rclpy.spin_once(monitor, timeout_sec=0.2)


def wait_for_tag_lock(monitor: MissionMonitor, timeout_s: float) -> bool:
    start = time.monotonic()
    while rclpy.ok() and not monitor.tag_locked:
        rclpy.spin_once(monitor, timeout_sec=0.2)
        if (time.monotonic() - start) >= timeout_s:
            monitor.get_logger().warn(
                f'AprilTag/ArUco lock timed out after {timeout_s:.1f}s — proceeding on odom/VO.'
            )
            return False
    return monitor.tag_locked


def run_roam_mode(navigator: BasicNavigator, monitor: MissionMonitor) -> None:
    roam_waypoints: List[Tuple[float, float, float, str]] = [
        (2.60, -1.10, 0.0, 'roam_wp_1_north_west'),
        (4.50, -1.05, -0.2, 'roam_wp_2_north_mid'),
        (6.80, -1.15, -1.57, 'roam_wp_3_north_east'),
        (7.85, -2.50, -1.57, 'roam_wp_4_excavation'),
        (6.80, -3.85, 3.14, 'roam_wp_5_south_east'),
        (4.50, -3.90, 3.14, 'roam_wp_6_south_mid'),
        (2.60, -3.75, 1.57, 'roam_wp_7_south_west'),
        (1.10, -1.10, 0.0, 'roam_wp_8_starting_zone'),
    ]

    monitor.set_state('ROAM_STARTING_TAG_CHECK')
    wait_for_tag_lock(monitor, min(monitor.tag_lock_timeout_s, 5.0))

    loop_idx = 0
    while rclpy.ok():
        loop_idx += 1
        monitor.set_state(f'ROAM_LOOP_{loop_idx}')
        for wx, wy, wyaw, wlabel in roam_waypoints:
            if not rclpy.ok():
                return
            goal = make_pose(navigator, wx, wy, wyaw)
            navigate_with_timeout(navigator, monitor, goal, wlabel, monitor.goal_timeout_s)
        if monitor.roam_loops > 0 and loop_idx >= monitor.roam_loops:
            monitor.set_state('ROAM_COMPLETE')
            return


def run_cac_cycle_mode(navigator: BasicNavigator, monitor: MissionMonitor) -> None:
    # 1. Starting-Zone ArUco / AprilTag initial localization lock (x in [0, 2], y in [-2, 0])
    # Reminder: verbally declare hands-free autonomy to the MCJ BEFORE leaving Starting Zone!
    monitor.set_state('STARTING_TAG_LOCK')
    locked = wait_for_tag_lock(monitor, monitor.tag_lock_timeout_s)
    monitor.get_logger().info(f'Starting-Zone fiducial locked: {locked}')

    for cycle in range(1, monitor.num_cycles + 1):
        if not rclpy.ok():
            return
        monitor.get_logger().info(f'=== Starting CAC 2027 Autonomy Cycle {cycle}/{monitor.num_cycles} ===')

        # 2. Slalom through Obstacle Zone (2.0 -> 7.5 m) avoiding boulders & craters -> Excavation Zone
        monitor.set_state('SLALOM_TO_EXCAVATION')
        ok = navigate_with_timeout(
            navigator,
            monitor,
            make_pose(navigator, 7.85, -3.00, 0.0),
            'EXCAVATION_ZONE',
            monitor.goal_timeout_s,
        )
        if not ok:
            monitor.get_logger().warn('Retrying Excavation Zone via alternate northern lane...')
            ok = navigate_with_timeout(
                navigator,
                monitor,
                make_pose(navigator, 7.80, -1.80, 0.0),
                'EXCAVATION_ZONE_ALT',
                monitor.goal_timeout_s,
            )
        if not ok:
            monitor.set_state('ABORTED_EXCAVATION_UNREACHABLE')
            return

        # 3. Excavation dwell (Excavation Zone ONLY; lift sand before leaving — NO bulldozing!)
        monitor.set_state('EXCAVATION_DWELL')
        dwell(monitor, monitor.excavation_dwell_s)

        # 4. Return STRAIGHT across Obstacle Zone DIRECTLY into Construction Zone (y <= -3.50)
        #    Detecting & avoiding both positive (boulders) AND negative (craters) obstacles.
        monitor.set_state('RETURN_DIRECT_TO_CONSTRUCTION')
        ok = navigate_with_timeout(
            navigator,
            monitor,
            make_pose(navigator, 1.00, -3.65, -math.pi * 0.5),
            'CONSTRUCTION_ZONE_DIRECT',
            monitor.goal_timeout_s,
        )
        if not ok:
            monitor.get_logger().warn('Retrying direct Construction Zone entry slightly east...')
            ok = navigate_with_timeout(
                navigator,
                monitor,
                make_pose(navigator, 1.55, -3.72, math.pi),
                'CONSTRUCTION_ZONE_ALT',
                monitor.goal_timeout_s,
            )

        # 5. Align INSIDE Construction Zone right at Berm Target edge (center [1.0, -4.25])
        monitor.set_state('BERM_APPROACH')
        ok_berm = navigate_with_timeout(
            navigator,
            monitor,
            make_pose(navigator, 1.00, -3.72, -math.pi * 0.5),
            'BERM_TARGET_INSIDE_CONSTRUCTION',
            monitor.goal_timeout_s,
        )

        # 6. Deposit sand onto 1.25 m x 0.90 m Berm Target
        monitor.set_state('DUMP_DWELL')
        dwell(monitor, monitor.dump_dwell_s)

        if not (ok or ok_berm):
            monitor.set_state('COMPLETE_WITH_BERM_OFFSET')
            return

    monitor.set_state('COMPLETE')


def main(args=None) -> None:
    rclpy.init(args=args)
    monitor = MissionMonitor()
    navigator = BasicNavigator()

    try:
        monitor.set_state('WAITING_FOR_NAV2')
        navigator.waitUntilNav2Active(localizer='bt_navigator')
        monitor.get_logger().info(
            f'Nav2 active! Launching mission mode={monitor.mode}, cycles={monitor.num_cycles}'
        )

        if monitor.mode == 'cac_cycle':
            run_cac_cycle_mode(navigator, monitor)
        else:
            run_roam_mode(navigator, monitor)
    except KeyboardInterrupt:
        monitor.get_logger().info('Mission interrupted by user; canceling active Nav2 task.')
        navigator.cancelTask()
    finally:
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
