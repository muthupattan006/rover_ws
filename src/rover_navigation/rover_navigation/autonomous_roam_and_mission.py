#!/usr/bin/env python3
"""
CAC 2027 Autonomous Roaming & Full-Autonomy Cycle Mission Node
with Rear Linear Actuator & Twin Drum Motor Control.

Matches chassis_frame7 (`chassis_description/urdf/chassis_frame7.urdf` FK):
  - Camera end = rover FRONT (+X in base_footprint)
  - Linear actuator + twin mud drums = rover BACK (-X in base_footprint)
  - Exact front_arm_joint FK drum center offsets behind base_footprint:
      arm_up  = 0.50 rad (travel/dump pose): drum_offset_m     = 0.5825 m (z=+0.220m, tip=-0.674m)
      arm_dig = 0.00 rad (excavation pose):  drum_dig_offset_m = 0.4799 m (z=+0.081m, teeth=-0.025m)
  - Mechanism topics consumed by `rover_hardware/base_controller_node.py`:
      /mechanism/actuator  (std_msgs/Float64, duty -1..1: negative=DOWN, positive=UP)
      /mechanism/drum      (std_msgs/Float64, duty -1..1: positive=FWD dig, negative=REV dump)
    Published continuously at 10 Hz during active phases so base_controller's
    0.5 s mechanism watchdog never times out.

Full Autonomy Cycle (`mode:=cac_cycle`):
  1. STARTING_TAG_LOCK              - Lock Starting-Zone ArUco/AprilTag (x in [0,2], y in [-2,0])
  2. SLALOM_TO_EXCAVATION           - Drive camera-first avoiding boulders (POS) & craters (NEG)
  3. EXCAVATION_TURN_BACK           - Rotate 180 deg so rear drums sit deep in Excavation Zone
  4. EXC_LINEAR_DOWN                - Lower linear actuator into sand (actuator < 0)
  5. EXC_DRUM_DIG                   - Rotate drum motor FORWARD to scoop sand (drum > 0)
  6. EXC_LINEAR_UP                  - Raise linear actuator to carry pose (NO bulldozing!)
  7. RETURN_DIRECT_TO_CONSTRUCTION  - Straight back across Obstacle Zone avoiding boulders & craters
  8. BERM_BACKSIDE_ALIGN            - Compute base pose from PTB (berm_x, berm_y) so REAR DRUMS
                                      (-0.5825 m along -X at arm_up=0.50 rad) sit DIRECTLY above berm!
  9. DUMP_REVERSE_DRUM              - Rotate drum motor in REVERSE (drum < 0) to build berm
 10. COMPLETE                       - Stop mechanism & publish final state
"""

import math
import time
from typing import List, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String


def compute_backside_target_pose(
    target_map_x: float,
    target_map_y: float,
    rover_yaw: float,
    drum_offset_m: float = 0.5825,
) -> Tuple[float, float, float]:
    """
    Compute the `base_footprint` (x, y, yaw) pose so the rover's REAR drum
    center (`-drum_offset_m` along local X) sits directly above (target_map_x, target_map_y).

    Example: Construction Berm at map (1.00, -4.25), camera facing NORTH (+pi/2), arm_up=0.50 rad:
      base_x = 1.00 + 0.5825 * cos(+pi/2) = 1.00
      base_y = -4.25 + 0.5825 * sin(+pi/2) = -3.6675  (inside Construction Zone y <= -3.50!)
      Rear drum check: (1.00 - 0.5825*0, -3.6675 - 0.5825*1) = (1.00, -4.25) EXACT!
    """
    base_x = target_map_x + drum_offset_m * math.cos(rover_yaw)
    base_y = target_map_y + drum_offset_m * math.sin(rover_yaw)
    return base_x, base_y, rover_yaw


def ptb_to_map_xy(ptb_x: float, ptb_y: float) -> Tuple[float, float]:
    """
    Convert Pre-Task Briefing (PTB) berm coordinates (X right, Y down from top-left
    Starting-Zone corner) into `map` frame (`cac_arena.yaml`: y in [-5, 0]).
    """
    return float(ptb_x), -float(ptb_y)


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
        self.declare_parameter('num_cycles', 1)          # 1 = 450 pts, 2+ = 600 pts Full Autonomy
        self.declare_parameter('roam_loops', 0)          # 0 = infinite
        self.declare_parameter('tag_lock_timeout_s', 12.0)
        self.declare_parameter('goal_timeout_s', 90.0)

        # PTB Construction Berm target coordinates (rulebook format: X right, Y downward)
        self.declare_parameter('berm_ptb_x', 1.00)
        self.declare_parameter('berm_ptb_y', 4.25)
        self.declare_parameter('dump_heading_rad', math.pi * 0.5)  # Camera faces NORTH (+Y), rear faces berm
        self.declare_parameter('drum_offset_m', 0.5825)            # exact chassis_frame7.urdf FK at arm_up=0.50 rad
        self.declare_parameter('drum_dig_offset_m', 0.4799)        # exact chassis_frame7.urdf FK at arm_dig=0.00 rad

        # Mechanism timings & duties (safe <= 0.6 per motor_controller.yaml)
        self.declare_parameter('linear_down_duty', -0.50)
        self.declare_parameter('linear_up_duty', 0.50)
        self.declare_parameter('drum_dig_duty', 0.60)              # Forward rotation = excavate
        self.declare_parameter('drum_dump_duty', -0.60)            # Reverse rotation = build berm
        self.declare_parameter('exc_lower_s', 2.5)
        self.declare_parameter('exc_dig_s', 4.0)
        self.declare_parameter('exc_raise_s', 2.5)
        self.declare_parameter('dump_reverse_s', 4.5)
        self.declare_parameter('dump_raise_s', 1.0)

        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.num_cycles = max(1, int(self.get_parameter('num_cycles').value))
        self.roam_loops = int(self.get_parameter('roam_loops').value)
        self.tag_lock_timeout_s = float(self.get_parameter('tag_lock_timeout_s').value)
        self.goal_timeout_s = float(self.get_parameter('goal_timeout_s').value)

        self.berm_ptb_x = float(self.get_parameter('berm_ptb_x').value)
        self.berm_ptb_y = float(self.get_parameter('berm_ptb_y').value)
        self.dump_yaw = float(self.get_parameter('dump_heading_rad').value)
        self.drum_offset_m = float(self.get_parameter('drum_offset_m').value)
        self.drum_dig_offset_m = float(self.get_parameter('drum_dig_offset_m').value)

        self.linear_down_duty = float(self.get_parameter('linear_down_duty').value)
        self.linear_up_duty = float(self.get_parameter('linear_up_duty').value)
        self.drum_dig_duty = float(self.get_parameter('drum_dig_duty').value)
        self.drum_dump_duty = float(self.get_parameter('drum_dump_duty').value)
        self.exc_lower_s = float(self.get_parameter('exc_lower_s').value)
        self.exc_dig_s = float(self.get_parameter('exc_dig_s').value)
        self.exc_raise_s = float(self.get_parameter('exc_raise_s').value)
        self.dump_reverse_s = float(self.get_parameter('dump_reverse_s').value)
        self.dump_raise_s = float(self.get_parameter('dump_raise_s').value)

        self.tag_locked = False
        self.create_subscription(Bool, '/apriltag/locked', self._tag_cb, 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)
        self.pub_drum = self.create_publisher(Float64, '/mechanism/drum', 10)
        self.pub_actuator = self.create_publisher(Float64, '/mechanism/actuator', 10)

    def _tag_cb(self, msg: Bool) -> None:
        self.tag_locked = bool(msg.data)

    def set_state(self, state: str) -> None:
        self.get_logger().info(f'[MISSION STATE] {state}')
        self.pub_state.publish(String(data=state))

    def publish_mechanism(self, drum_duty: float, actuator_duty: float) -> None:
        self.pub_drum.publish(Float64(data=float(drum_duty)))
        self.pub_actuator.publish(Float64(data=float(actuator_duty)))

    def stop_mechanism(self) -> None:
        for _ in range(3):
            self.publish_mechanism(0.0, 0.0)
            time.sleep(0.02)

    def run_mechanism_phase(self, label: str, drum_duty: float, actuator_duty: float, duration_s: float) -> None:
        """Stream mechanism commands at 10 Hz so base_controller's 0.5 s watchdog stays fed."""
        self.set_state(label)
        self.get_logger().info(
            f'Mechanism phase {label}: drum={drum_duty:+.2f}, actuator={actuator_duty:+.2f} for {duration_s:.1f}s'
        )
        end_t = time.monotonic() + max(0.0, duration_s)
        while rclpy.ok() and time.monotonic() < end_t:
            self.publish_mechanism(drum_duty, actuator_duty)
            rclpy.spin_once(self, timeout_sec=0.1)
        self.stop_mechanism()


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
        monitor.publish_mechanism(0.0, 0.0)  # Keep mechanism explicitly stopped during transit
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
            navigate_with_timeout(navigator, monitor, make_pose(navigator, wx, wy, wyaw), wlabel, monitor.goal_timeout_s)
        if monitor.roam_loops > 0 and loop_idx >= monitor.roam_loops:
            monitor.set_state('ROAM_COMPLETE')
            return


def run_cac_cycle_mode(navigator: BasicNavigator, monitor: MissionMonitor) -> None:
    berm_x, berm_y = ptb_to_map_xy(monitor.berm_ptb_x, monitor.berm_ptb_y)
    dump_bx, dump_by, dump_yaw = compute_backside_target_pose(
        berm_x, berm_y, monitor.dump_yaw, monitor.drum_offset_m
    )
    monitor.get_logger().info(
        f'PTB berm ({monitor.berm_ptb_x:.2f}, {monitor.berm_ptb_y:.2f}) -> map ({berm_x:.2f}, {berm_y:.2f}) | '
        f'Backside dump base pose: ({dump_bx:.2f}, {dump_by:.2f}, yaw={math.degrees(dump_yaw):+.0f} deg)'
    )

    # 1. Starting-Zone ArUco / AprilTag lock
    monitor.set_state('STARTING_TAG_LOCK')
    locked = wait_for_tag_lock(monitor, monitor.tag_lock_timeout_s)
    monitor.get_logger().info(f'Starting-Zone fiducial locked: {locked}')

    for cycle in range(1, monitor.num_cycles + 1):
        if not rclpy.ok():
            return
        monitor.get_logger().info(f'=== Starting CAC 2027 Autonomy Cycle {cycle}/{monitor.num_cycles} ===')

        # 2. Outbound camera-first slalom through Obstacle Zone -> Excavation Zone
        monitor.set_state('SLALOM_TO_EXCAVATION')
        ok = navigate_with_timeout(
            navigator, monitor, make_pose(navigator, 7.80, -2.55, 0.0), 'EXCAVATION_ZONE', monitor.goal_timeout_s
        )
        if not ok:
            ok = navigate_with_timeout(
                navigator, monitor, make_pose(navigator, 7.80, -1.80, 0.0), 'EXCAVATION_ZONE_ALT', monitor.goal_timeout_s
            )
        if not ok:
            monitor.set_state('ABORTED_EXCAVATION_UNREACHABLE')
            return

        # 3. Turn 180 deg so rear drums (-0.48 m dig / -0.58 m raised) sit deep inside Excavation Zone (x ~ 8.28 m)
        monitor.set_state('EXCAVATION_TURN_BACK')
        navigate_with_timeout(
            navigator, monitor, make_pose(navigator, 7.80, -2.55, math.pi), 'EXCAVATION_DRUMS_IN', monitor.goal_timeout_s
        )

        # 4-6. Excavation mechanism sequence: LINEAR DOWN -> DRUM FWD DIG -> LINEAR UP (NO bulldozing!)
        monitor.run_mechanism_phase('EXC_LINEAR_DOWN', 0.0, monitor.linear_down_duty, monitor.exc_lower_s)
        monitor.run_mechanism_phase('EXC_DRUM_DIG', monitor.drum_dig_duty, 0.0, monitor.exc_dig_s)
        monitor.run_mechanism_phase('EXC_LINEAR_UP', 0.0, monitor.linear_up_duty, monitor.exc_raise_s)

        # 7. Return STRAIGHT across Obstacle Zone directly to Construction Zone (y <= -3.50)
        monitor.set_state('RETURN_DIRECT_TO_CONSTRUCTION')
        staging_x = min(1.85, dump_bx + 0.65)
        staging_y = max(-4.40, min(-3.55, dump_by))
        ok = navigate_with_timeout(
            navigator,
            monitor,
            make_pose(navigator, staging_x, staging_y, math.pi),
            'CONSTRUCTION_STAGING',
            monitor.goal_timeout_s,
        )

        # 8. Align rover BACKSIDE drums (-0.5825 m at arm_up=0.50 rad) directly over PTB berm (berm_x, berm_y)
        monitor.set_state('BERM_BACKSIDE_ALIGN')
        ok_berm = navigate_with_timeout(
            navigator,
            monitor,
            make_pose(navigator, dump_bx, dump_by, dump_yaw),
            f'BERM_DRUMS_OVER_{monitor.berm_ptb_x:.2f}_{monitor.berm_ptb_y:.2f}',
            monitor.goal_timeout_s,
        )

        # 9. Reverse drum rotation to deposit sand and form Berm right on top of (berm_x, berm_y)
        monitor.run_mechanism_phase('DUMP_REVERSE_DRUM', monitor.drum_dump_duty, 0.0, monitor.dump_reverse_s)
        monitor.run_mechanism_phase('DUMP_CLEAR_RAISE', 0.0, monitor.linear_up_duty, monitor.dump_raise_s)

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
            f'Nav2 active! Launching mode={monitor.mode}, cycles={monitor.num_cycles}, '
            f'PTB berm=({monitor.berm_ptb_x:.2f}, {monitor.berm_ptb_y:.2f})'
        )
        if monitor.mode == 'cac_cycle':
            run_cac_cycle_mode(navigator, monitor)
        else:
            run_roam_mode(navigator, monitor)
    except KeyboardInterrupt:
        monitor.get_logger().info('Mission interrupted; stopping mechanism and canceling Nav2 task.')
        monitor.stop_mechanism()
        navigator.cancelTask()
    finally:
        monitor.stop_mechanism()
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
