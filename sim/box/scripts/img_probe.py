#!/usr/bin/env python3
"""img_probe.py - count sensor_msgs/Image per topic for N seconds (rclpy, sensor-data QoS)."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

secs = float(sys.argv[1])
topics = sys.argv[2:]
rclpy.init()
node = Node("img_probe")
counts = {t: 0 for t in topics}
shape = {}


def mk(t):
    def cb(m):
        counts[t] += 1
        shape[t] = (m.width, m.height, m.encoding)
    return cb


for t in topics:
    node.create_subscription(Image, t, mk(t), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 2:  # discovery warm-up
    rclpy.spin_once(node, timeout_sec=0.05)
for t in topics:
    counts[t] = 0
t0 = time.time()
while time.time() - t0 < secs:
    rclpy.spin_once(node, timeout_sec=0.05)
for t in topics:
    print(f"{t.split('/')[4]}: {counts[t] / secs:5.1f} Hz {shape.get(t)}", flush=True)
