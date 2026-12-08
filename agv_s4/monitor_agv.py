#!/usr/bin/env python3

import math
import time
import rclpy

from std_msgs.msg import Float32, Float32MultiArray
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node("monitor_agv")

state = "UNKNOWN"
last_safety = 0
last_print = 0

def cb_safety(msg):
    global state, last_safety

    state = {
        0.0: "FREE",
        1.0: "CAUTION",
        2.0: "STOP"
    }.get(msg.data, "INVALID")

    last_safety = time.monotonic()

def cb_debug(msg):
    global last_print

    now = time.monotonic()

    if now - last_print < 0.25:
        return

    d = msg.data

    if len(d) < 16:
        return

    last_print = now

    safety = (
        state if now - last_safety < 0.5
        else "SIN DATOS"
    )

    print(
        f"T:{d[0]:8.2f} | "
        f"{safety:10s} | "
        f"IZQ: {-d[5]:7.2f} RPM | "
        f"DER: {-d[2]:7.2f} RPM | "
        f"PWM: {d[6]:6.1f}/{d[3]:6.1f} | "
        f"Yaw: {math.degrees(d[12]):7.2f} | "
        f"Avance: {d[8]:7.2f} cm | "
        f"IMU: {'OK' if d[15] == 1 else 'FAIL'}",
        flush=True
    )

node.create_subscription(
    Float32, "/agv/safety_state", cb_safety, 10
)

node.create_subscription(
    Float32MultiArray, "/agv/debug",
    cb_debug, qos_profile_sensor_data
)

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
