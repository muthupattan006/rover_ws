"""Project-wide QoS conventions.

Publishers of sensor data use RELIABLE so that every subscriber type
(RViz, rosbag, Nav2, slam_toolbox) can connect. Subscribers to sensor data
use BEST_EFFORT, which is compatible with both reliable and best-effort
publishers and never blocks on slow Wi-Fi links.
"""
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)

SENSOR_SUB_QOS = qos_profile_sensor_data

SENSOR_PUB_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE)

COMMAND_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE)

# Latched state (e.g. software e-stop): late joiners receive the last value.
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)
