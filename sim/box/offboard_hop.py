#!/usr/bin/env python3
"""offboard_hop.py - smoke test for PX4 v1.17 SITL over uXRCE-DDS.

arm -> offboard climb to 10 m -> hover 10 s -> NAV_LAND -> wait for disarm.

Run (inside the pixi env, with px4_msgs built in ws/ and the Agent + PX4 running):
    pixi run python offboard_hop.py [--alt 10] [--hover 10] [--ns ""]

Topic names are PX4 v1.17: versioned messages carry a _vN suffix
(vehicle_status_v1, vehicle_local_position_v1). Altitude = -z (NED).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

NAV_STATE_OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
ARMED = VehicleStatus.ARMING_STATE_ARMED


class OffboardHop(Node):
    def __init__(self, alt: float, hover_s: float, ns: str, timeout_s: float, sysid: int):
        super().__init__("offboard_hop")
        p = ns.rstrip("/")
        self.sysid = sysid
        self.alt_target = alt
        self.hover_s = hover_s
        self.timeout_s = timeout_s

        self.pub_ocm = self.create_publisher(OffboardControlMode, f"{p}/fmu/in/offboard_control_mode", PX4_QOS)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, f"{p}/fmu/in/trajectory_setpoint", PX4_QOS)
        self.pub_cmd = self.create_publisher(VehicleCommand, f"{p}/fmu/in/vehicle_command", PX4_QOS)

        self.create_subscription(VehicleLocalPosition, f"{p}/fmu/out/vehicle_local_position_v1", self.on_lpos, PX4_QOS)
        self.create_subscription(VehicleStatus, f"{p}/fmu/out/vehicle_status_v1", self.on_status, PX4_QOS)
        self.create_subscription(VehicleLandDetected, f"{p}/fmu/out/vehicle_land_detected", self.on_land, PX4_QOS)

        self.lpos = None
        self.status = None
        self.landed = None
        self.state = "WAIT_READY"
        self.t0 = time.monotonic()
        self.t_state = self.t0
        self.ticks = 0
        self.hold_xy = (0.0, 0.0)
        self.max_alt = -math.inf
        self.last_log = 0.0
        self.last_arm_try = 0.0
        self.result = None

        self.create_timer(0.1, self.tick)  # 10 Hz: offboard heartbeat must be > 2 Hz
        self.log(f"node up (ns='{p}', sysid={sysid}), waiting for PX4 topics")

    # ---------- subscriptions ----------
    def on_lpos(self, m: VehicleLocalPosition):
        self.lpos = m
        if m.z_valid:
            self.max_alt = max(self.max_alt, -m.z)

    def on_status(self, m: VehicleStatus):
        self.status = m

    def on_land(self, m: VehicleLandDetected):
        self.landed = m.landed

    # ---------- helpers ----------
    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def alt(self) -> float:
        return float("nan") if self.lpos is None else -self.lpos.z

    def log(self, msg: str):
        t = time.monotonic() - self.t0
        print(f"[hop t={t:6.1f}s] {msg}", flush=True)

    def set_state(self, s: str):
        self.log(f"STATE {self.state} -> {s}  alt={self.alt():.2f} m")
        self.state = s
        self.t_state = time.monotonic()

    def cmd(self, command: int, p1: float = 0.0, p2: float = 0.0, p7: float = 0.0):
        m = VehicleCommand()
        m.timestamp = self.now_us()
        m.command = command
        m.param1, m.param2, m.param7 = float(p1), float(p2), float(p7)
        m.target_system = self.sysid  # PX4 MAV_SYS_ID = instance + 1
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def heartbeat(self):
        ocm = OffboardControlMode()
        ocm.timestamp = self.now_us()
        ocm.position = True
        self.pub_ocm.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = self.now_us()
        sp.position = [self.hold_xy[0], self.hold_xy[1], -self.alt_target]
        nan = float("nan")
        sp.velocity = [nan, nan, nan]
        sp.acceleration = [nan, nan, nan]
        sp.yaw = nan  # keep current heading
        self.pub_sp.publish(sp)

    # ---------- state machine ----------
    def tick(self):
        now = time.monotonic()
        if now - self.t0 > self.timeout_s and self.result is None:
            self.result = "TIMEOUT"
            self.log(f"RESULT TIMEOUT in state {self.state}")
            raise SystemExit

        st = self.status
        armed = st is not None and st.arming_state == ARMED

        if now - self.last_log >= 0.5 and self.lpos is not None:
            self.last_log = now
            nav = st.nav_state if st else -1
            self.log(
                f"alt={self.alt():6.2f} m  z_valid={self.lpos.z_valid}  "
                f"armed={armed}  nav_state={nav}  landed={self.landed}  state={self.state}"
            )

        if self.state in ("WAIT_READY", "WARMUP", "CLIMB", "HOVER"):
            self.heartbeat()

        if self.state == "WAIT_READY":
            ok = (
                st is not None
                and self.lpos is not None
                and self.lpos.xy_valid
                and self.lpos.z_valid
                and st.pre_flight_checks_pass
            )
            if ok:
                self.hold_xy = (self.lpos.x, self.lpos.y)
                self.set_state("WARMUP")
                self.ticks = 0

        elif self.state == "WARMUP":
            self.ticks += 1
            if self.ticks >= 15 and now - self.last_arm_try > 2.0:
                self.last_arm_try = now
                self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)  # custom mode, PX4 main mode 6 = OFFBOARD
                self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.log("sent DO_SET_MODE(OFFBOARD) + ARM")
            if armed and st.nav_state == NAV_STATE_OFFBOARD:
                self.set_state("CLIMB")

        elif self.state == "CLIMB":
            if self.alt() >= self.alt_target - 0.3:
                self.set_state("HOVER")
            elif now - self.t_state > 40:
                self.result = "CLIMB_TIMEOUT"
                self.log("RESULT CLIMB_TIMEOUT")
                raise SystemExit

        elif self.state == "HOVER":
            if now - self.t_state >= self.hover_s:
                self.cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.set_state("LAND")

        elif self.state == "LAND":
            if not armed and self.landed:
                self.set_state("DONE")
                self.result = "OK"
                self.log(f"RESULT OK  max_alt={self.max_alt:.2f} m  final_alt={self.alt():.2f} m  "
                         f"flight_time={now - self.t0:.1f} s")
                raise SystemExit
            if now - self.t_state > 5 and st is not None and st.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND and armed:
                self.cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)  # resend if PX4 missed it
                self.t_state = now


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alt", type=float, default=10.0)
    ap.add_argument("--hover", type=float, default=10.0)
    ap.add_argument("--ns", default="", help="topic namespace prefix for multi-vehicle, e.g. /px4_1")
    ap.add_argument("--timeout", type=float, default=180.0)
    ap.add_argument("--sysid", type=int, default=None, help="target MAV_SYS_ID (default: 1, or N+1 for --ns /px4_N)")
    args = ap.parse_args()
    if args.sysid is None:
        tail = args.ns.rstrip("/").rsplit("_", 1)
        args.sysid = int(tail[1]) + 1 if args.ns and len(tail) == 2 and tail[1].isdigit() else 1

    rclpy.init()
    node = OffboardHop(args.alt, args.hover, args.ns, args.timeout, args.sysid)
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    result = node.result
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if result == "OK" else 1)


if __name__ == "__main__":
    main()
