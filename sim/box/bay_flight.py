#!/usr/bin/env python3
"""bay_flight.py - one PX4 x500 in our world: hub pad -> hub pad over the terrain, offboard over uXRCE-DDS.

    per leg (--legs beach,hill = one leg; beach,hill,beach = there and back):
    arm on the pad -> climb to 30 m above it -> transit to the next hub at >= AGL + margin above the terrain
    (altitude profile with look-ahead over a corridor) -> hover 30 m above that pad -> descend to 4 m ->
    NAV_LAND on the plate -> wait for disarm -> (next leg: re-arm on that pad).

Numbers come from /fmu/out/vehicle_local_position_v1 mapped into the world frame (baylib.Bay). At the end the
real (Gazebo) model pose is read with `gz model -p` to measure where it actually stopped.

Run on the box (Agent + PX4 + gz with world bc up, e.g. scripts/up.sh gz_x500_mono_cam_down bc):
    pixi run python bay_flight.py [--legs beach,hill] [--agl 30] [--margin 3] [--speed 8] [--model x500_mono_cam_down_0]
The world is env ROBOLAB_WORLD (bc; scripts/bay_run.sh exports it), see baylib. bc: the route beach -> hill
is 1.19 km over Newcastle Island (bare-earth lidar, no trees in the world); flown on the box 2026-11-20.
The vehicle must stand on the first pad of --legs, disarmed (the start pose is checked: < 3 m from its centre).
Writes logs/bay-track.csv and logs/bay-flight-summary.json; exit 0 and "RESULT OK" if every leg landed on its plate.
"""
import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)

from baylib import Bay

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
ARMED = VehicleStatus.ARMING_STATE_ARMED
HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.join(HERE, 'logs')
NAN = float('nan')


def route_profile(bay, a, b, agl, margin, lookahead, corridor, step=2.0):
    """Altitude (m above the sea) to hold along the straight route a -> b: the max terrain within +-corridor
    across the track and [s - 30 m, s + lookahead] along it, plus agl + margin."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    L = float(np.linalg.norm(b - a))
    d = (b - a) / L
    nrm = np.array([-d[1], d[0]])
    s = np.arange(0.0, L + step, step)
    s[-1] = L
    lat = np.linspace(-corridor, corridor, 7)
    pts = a[None, None, :] + s[:, None, None] * d[None, None, :] + lat[None, :, None] * nrm[None, None, :]
    across = bay.ground(pts[..., 0], pts[..., 1]).max(axis=1)
    alt = np.empty_like(s)
    for i, si in enumerate(s):
        w = (s >= si - 30.0) & (s <= si + lookahead)
        alt[i] = across[w].max() + agl + margin
    return s, alt, L, d


class BayFlight(Node):
    def __init__(self, args):
        super().__init__('bay_flight')
        self.a = args
        self.bay = Bay()
        names = [n.strip() for n in args.legs.split(',') if n.strip()]
        bad = [n for n in names if n not in self.bay.pads]
        if len(names) < 2 or bad or any(a == b for a, b in zip(names, names[1:])):
            raise SystemExit('--legs %r: need >= 2 pads of %s, no pad twice in a row' % (args.legs, sorted(self.bay.pads)))
        self.legs = list(zip(names, names[1:]))
        self.leg = -1
        self.leg_reports = []
        self.timeout = args.timeout or 480.0 * len(self.legs)

        self.pub_ocm = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.pub_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, PX4_QOS)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, PX4_QOS)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.on_land, PX4_QOS)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_batt, PX4_QOS)

        self.lpos = self.status = self.landed = None
        self.batt = NAN
        self.ref = None              # (ref_lat, ref_lon) of PX4's local frame, deg
        self.state = 'WAIT_READY'
        self.t0 = time.monotonic()
        self.t_state = self.t0
        self.ticks = 0
        self.last_arm_try = 0.0
        self.last_log = 0.0
        self.result = None
        self.sp_world = None         # (x, y, z) world setpoint
        self.sp_vel = (NAN, NAN, NAN)
        self.s_ref = 0.0
        self.v_ref = 0.0
        self.z_desc = None
        self.settle_since = None
        self.track = []              # rows for the CSV
        self.min_agl = {}            # "leg:phase" -> (agl, x, y)
        self.max_speed = 0.0
        self.t_takeoff = None
        os.makedirs(LOGS, exist_ok=True)
        self.dt = 0.05
        self.setup_leg(0)
        self.create_timer(self.dt, self.tick)  # 20 Hz setpoints (offboard needs > 2 Hz)

    def setup_leg(self, i):
        a = self.a
        self.leg = i
        self.src, self.dst = self.bay.pads[self.legs[i][0]], self.bay.pads[self.legs[i][1]]
        A, B = self.src['center_m'], self.dst['center_m']
        self.s_tab, self.alt_tab, self.L, self.dir = route_profile(self.bay, A, B, a.agl, a.margin, a.lookahead,
                                                                   a.corridor)
        self.A, self.B = np.asarray(A, float), np.asarray(B, float)
        self.alt_tab = np.maximum(self.alt_tab, self.src['top_z_m'] + a.agl)
        self.ticks = 0
        self.t_takeoff = None
        self.log('leg %d/%d %s -> %s: route %.1f m, terrain under route %.1f..%.1f m, hold altitude %.1f..%.1f m '
                 '(agl %.0f + margin %.0f)'
                 % (i + 1, len(self.legs), self.src['name'], self.dst['name'], self.L,
                    self.alt_tab.min() - a.agl - a.margin, self.alt_tab.max() - a.agl - a.margin,
                    self.alt_tab.min(), self.alt_tab.max(), a.agl, a.margin))

    # ---------- subscriptions
    def on_lpos(self, m):
        self.lpos = m
        if self.ref is None or not (m.xy_valid and m.z_valid and m.xy_global):
            return
        x, y, z = self.bay.to_world(m)
        g = float(self.bay.ground(x, y))
        agl = z - g
        spd = math.sqrt(m.vx ** 2 + m.vy ** 2 + m.vz ** 2)
        t = time.monotonic() - self.t0
        if self.state not in ('WAIT_READY', 'WARMUP', 'PAUSE'):
            self.track.append((round(t, 3), m.timestamp, round(x, 3), round(y, 3), round(z, 3), round(g, 3), round(agl, 3),
                               round(m.vx, 3), round(m.vy, 3), round(m.vz, 3), round(spd, 3), self.state,
                               round(self.batt, 4), self.leg + 1))
            self.max_speed = max(self.max_speed, spd)
            key = '%d:%s' % (self.leg + 1, self.state)
            prev = self.min_agl.get(key)
            if prev is None or agl < prev[0]:
                self.min_agl[key] = (agl, x, y)

    def on_status(self, m):
        self.status = m

    def on_land(self, m):
        self.landed = m.landed

    def on_batt(self, m):
        self.batt = m.remaining

    # ---------- helpers
    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def log(self, msg):
        print('[bay t=%6.1fs] %s' % (time.monotonic() - self.t0, msg), flush=True)

    def world(self):
        return self.bay.to_world(self.lpos)

    def set_state(self, s):
        x, y, z = self.world()
        self.log('STATE %s -> %s  pos=(%.1f, %.1f, %.2f) agl=%.2f' % (self.state, s, x, y, z, z - float(self.bay.ground(x, y))))
        self.state = s
        self.t_state = time.monotonic()
        self.settle_since = None

    def cmd(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp = self.now_us()
        m.command = command
        m.param1, m.param2 = float(p1), float(p2)
        m.target_system, m.target_component = 1, 1
        m.source_system, m.source_component = 1, 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def send_setpoint(self):
        ocm = OffboardControlMode()
        ocm.timestamp = self.now_us()
        ocm.position = True
        ocm.velocity = not math.isnan(self.sp_vel[0])
        self.pub_ocm.publish(ocm)
        sp = TrajectorySetpoint()
        sp.timestamp = self.now_us()
        lx, ly, lz = self.bay.to_local(*self.sp_world, self.lpos.ref_lat, self.lpos.ref_lon)
        sp.position = [float(lx), float(ly), float(lz)]
        vx_e, vy_n, vz_u = self.sp_vel
        sp.velocity = [float(vy_n), float(vx_e), float(-vz_u) if not math.isnan(vz_u) else NAN]  # ENU -> NED
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = NAN
        self.pub_sp.publish(sp)

    def alt_at(self, s):
        return float(np.interp(s, self.s_tab, self.alt_tab))

    def settled(self, xy_tol, z_tol, v_tol, hold_s, target):
        x, y, z = self.world()
        m = self.lpos
        ok = (math.hypot(x - target[0], y - target[1]) < xy_tol and abs(z - target[2]) < z_tol
              and math.sqrt(m.vx ** 2 + m.vy ** 2 + m.vz ** 2) < v_tol)
        now = time.monotonic()
        if not ok:
            self.settle_since = None
            return False
        if self.settle_since is None:
            self.settle_since = now
        return now - self.settle_since >= hold_s

    def fail(self, why):
        self.result = why
        self.log('RESULT %s in state %s' % (why, self.state))
        raise SystemExit

    # ---------- state machine
    def tick(self):
        now = time.monotonic()
        if now - self.t0 > self.timeout and self.result is None:
            self.fail('TIMEOUT')
        st, m = self.status, self.lpos
        armed = st is not None and st.arming_state == ARMED
        if m is not None and self.ref is not None and now - self.last_log >= 2.0:
            self.last_log = now
            x, y, z = self.world()
            self.log('pos=(%7.1f, %7.1f, %6.2f) agl=%6.2f v=%4.1f batt=%.2f nav=%s state=%s'
                     % (x, y, z, z - float(self.bay.ground(x, y)), math.sqrt(m.vx ** 2 + m.vy ** 2 + m.vz ** 2),
                        self.batt, st.nav_state if st else -1, self.state))

        if self.state == 'WAIT_READY':
            ok = (st is not None and m is not None and self.landed is not None and m.xy_valid and m.z_valid
                  and m.xy_global and st.pre_flight_checks_pass)
            if ok:
                self.ref = (m.ref_lat, m.ref_lon)
                x, y, z = self.world()
                self.log('PX4 local reference at world (%.3f, %.3f); vehicle at (%.3f, %.3f, %.3f); %s pad centre '
                         '(%.1f, %.1f) top %.2f' % (*self.bay.ref_world(*self.ref), x, y, z, self.src['name'],
                                                    *self.src['center_m'], self.src['top_z_m']))
                if st.arming_state == ARMED or not self.landed:
                    self.fail('NOT_IDLE')      # someone is flying it: never take a vehicle that is armed / in the air
                if math.hypot(x - self.src['center_m'][0], y - self.src['center_m'][1]) > 3.0:
                    self.fail('NOT_ON_%s_PAD' % self.src['name'].upper())
                self.sp_world = (x, y, z)
                self.set_state('WARMUP')
            return

        if self.state in ('WARMUP', 'CLIMB', 'TRANSIT', 'HOVER', 'DESCEND'):
            self.send_setpoint()

        if self.state == 'WARMUP':
            self.ticks += 1
            if self.ticks >= 30 and now - self.last_arm_try > 2.0:
                self.last_arm_try = now
                self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)  # custom mode, main mode 6 = OFFBOARD
                self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.log('sent DO_SET_MODE(OFFBOARD) + ARM')
            if armed and st.nav_state == OFFBOARD:
                self.t_takeoff = now
                bx, by = self.src['center_m']
                self.sp_world = (bx, by, self.src['top_z_m'] + self.a.agl)
                self.set_state('CLIMB')
            elif now - self.t_state > 60:
                self.fail('ARM_TIMEOUT')

        elif self.state == 'CLIMB':
            if self.settled(1.0, 0.4, 0.3, 2.0, self.sp_world):
                self.s_ref, self.v_ref = 0.0, 0.0
                self.set_state('TRANSIT')
            elif now - self.t_state > 60:
                self.fail('CLIMB_TIMEOUT')

        elif self.state == 'TRANSIT':
            # time-based reference along the route, trapezoidal speed, never more than 15 m ahead of the vehicle
            x, y, _ = self.world()
            s_veh = float(np.dot(np.array([x, y]) - self.A, self.dir))
            v_cap = min(self.a.speed, math.sqrt(max(0.0, 2 * self.a.accel * (self.L - self.s_ref))))
            self.v_ref = min(v_cap, self.v_ref + self.a.accel * self.dt)
            if self.s_ref - s_veh > 15.0:
                self.v_ref = min(self.v_ref, max(0.0, self.a.speed * 0.25))
            self.s_ref = min(self.L, self.s_ref + self.v_ref * self.dt)
            p = self.A + self.dir * self.s_ref
            z_sp = self.alt_at(self.s_ref)
            dz = (self.alt_at(min(self.L, self.s_ref + 2.0)) - self.alt_at(max(0.0, self.s_ref - 2.0))) / 4.0
            self.sp_world = (p[0], p[1], z_sp)
            self.sp_vel = (self.dir[0] * self.v_ref, self.dir[1] * self.v_ref, dz * self.v_ref)
            if self.s_ref >= self.L - 1e-6:
                self.sp_vel = (NAN, NAN, NAN)
                hx, hy = self.dst['center_m']
                self.sp_world = (hx, hy, self.alt_at(self.L))
                if math.hypot(x - hx, y - hy) < 2.0:
                    self.sp_world = (hx, hy, self.dst['top_z_m'] + self.a.agl)
                    self.set_state('HOVER')
            if now - self.t_state > 300:
                self.fail('TRANSIT_TIMEOUT')

        elif self.state == 'HOVER':
            if self.settled(0.5, 0.4, 0.3, 3.0, self.sp_world):
                self.z_desc = self.sp_world[2]
                self.set_state('DESCEND')
            elif now - self.t_state > 60:
                self.fail('HOVER_TIMEOUT')

        elif self.state == 'DESCEND':
            hx, hy = self.dst['center_m']
            z_end = self.dst['top_z_m'] + 4.0
            self.z_desc = max(z_end, self.z_desc - 1.5 * self.dt)
            self.sp_world = (hx, hy, self.z_desc)
            if self.z_desc <= z_end and self.settled(0.25, 0.3, 0.15, 3.0, self.sp_world):
                self.cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.set_state('LAND')
            elif now - self.t_state > 90:
                self.fail('DESCEND_TIMEOUT')

        elif self.state == 'LAND':
            if not armed and self.landed:
                self.leg_done(now)
                if self.leg + 1 < len(self.legs):
                    self.set_state('PAUSE')
                else:
                    self.set_state('DONE')
                    self.finish()
                    raise SystemExit
            if now - self.t_state > 5 and st is not None and armed and \
                    st.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.t_state = now
            if now - self.t_state > 90:
                self.fail('LAND_TIMEOUT')

        elif self.state == 'PAUSE':
            # disarmed on the pad between legs: a few s, then the next leg from here (setpoints restart in WARMUP)
            if now - self.t_state > 3.0:
                x, y, z = self.world()
                self.setup_leg(self.leg + 1)
                self.sp_world = (x, y, z)
                self.sp_vel = (NAN, NAN, NAN)
                self.set_state('WARMUP')

    # ---------- report
    def leg_done(self, now):
        """One leg ended disarmed: where did it stop (PX4 and Gazebo ground truth) vs the target plate."""
        x, y, z = self.world()
        hx, hy = self.dst['center_m']
        gz = gz_model_pose(self.a.model)
        half = self.dst['size_m'] / 2
        n = self.leg + 1
        cruise = [v[0] for k, v in self.min_agl.items() if k in ('%d:TRANSIT' % n, '%d:HOVER' % n)]
        rep = dict(
            leg=n, from_pad=self.src['name'], to_pad=self.dst['name'], result=None,
            flight_time_s=round(now - self.t_takeoff, 1),
            route_m=round(self.L, 1),
            landed_px4=dict(world=[round(x, 3), round(y, 3), round(z, 3)], dist_to_pad_centre_m=round(math.hypot(x - hx, y - hy), 3)),
            landed_gz=None if gz is None else dict(world=[round(v, 3) for v in gz],
                                                  dist_to_pad_centre_m=round(math.hypot(gz[0] - hx, gz[1] - hy), 3),
                                                  above_pad_top_m=round(gz[2] - self.dst['top_z_m'], 3)),
            pad=dict(name=self.dst['name'], centre=[hx, hy], top_z_m=self.dst['top_z_m'], size_m=self.dst['size_m']),
            min_agl_cruise_m=round(min(cruise), 2) if cruise else None,
            battery_at_landing=round(self.batt, 3),
        )
        ref = gz if gz is not None else (x, y, z)
        on_plate = abs(ref[0] - hx) < half and abs(ref[1] - hy) < half and abs(ref[2] - self.dst['top_z_m']) < 0.5
        rep['result'] = 'OK' if on_plate else 'LANDED_OFF_PLATE'
        self.leg_reports.append(rep)
        self.log('LEG %d %s -> %s: %s  landed px4=(%.2f, %.2f, %.2f) gz=%s  dist to pad centre px4 %.2f m, gz %s m  '
                 'min AGL cruise %.2f m  flight %.1f s'
                 % (n, self.src['name'], self.dst['name'], rep['result'], x, y, z, gz,
                    rep['landed_px4']['dist_to_pad_centre_m'],
                    None if gz is None else rep['landed_gz']['dist_to_pad_centre_m'], rep['min_agl_cruise_m'] or NAN,
                    rep['flight_time_s']))

    def finish(self):
        ok = len(self.leg_reports) == len(self.legs) and all(r['result'] == 'OK' for r in self.leg_reports)
        rep = dict(
            result='OK' if ok else 'LANDED_OFF_PLATE',
            world=self.bay.name,
            legs=self.leg_reports,
            max_speed_ms=round(self.max_speed, 2),
            px4_ref_world=[round(v, 3) for v in self.bay.ref_world(*self.ref)],
            min_agl_m={k: dict(agl=round(v[0], 2), at=[round(v[1], 1), round(v[2], 1)]) for k, v in self.min_agl.items()},
            params=dict(legs=self.a.legs, agl=self.a.agl, margin=self.a.margin, speed=self.a.speed,
                        lookahead=self.a.lookahead, corridor=self.a.corridor),
            battery_end=round(self.batt, 3),
            samples=len(self.track),
        )
        self.result = rep['result']
        with open(os.path.join(LOGS, 'bay-flight-summary.json'), 'w') as f:
            json.dump(rep, f, indent=1)
        with open(os.path.join(LOGS, 'bay-track.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'px4_ts_us', 'x_east_m', 'y_north_m', 'z_m', 'ground_m', 'agl_m', 'vn', 've', 'vd', 'speed',
                        'state', 'battery', 'leg'])
            w.writerows(self.track)
        self.log('RESULT %s  (%d legs: %s)' % (rep['result'], len(self.leg_reports),
                                               ', '.join('%s->%s %s' % (r['from_pad'], r['to_pad'], r['result'])
                                                         for r in self.leg_reports)))


def gz_model_pose(name):
    """Ground truth from Gazebo: `gz model -m <name> -p` -> (x, y, z) or None."""
    try:
        out = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=15,
                             env=dict(os.environ, GZ_IP='127.0.0.1')).stdout
    except Exception:
        return None
    m = re.search(r'\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)\s*\]', out.split('XYZ')[-1] if 'XYZ' in out else out)
    return tuple(float(v) for v in m.groups()) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--legs', default='beach,hill', help='pads in flight order, e.g. beach,hill,beach (there and back)')
    ap.add_argument('--agl', type=float, default=30.0, help='min height above terrain and the climb height')
    ap.add_argument('--margin', type=float, default=3.0, help='extra height on the transit')
    ap.add_argument('--speed', type=float, default=8.0)
    ap.add_argument('--accel', type=float, default=1.0)
    ap.add_argument('--lookahead', type=float, default=120.0, help='m of route ahead whose terrain sets the altitude')
    ap.add_argument('--corridor', type=float, default=15.0, help='+- m across the track')
    ap.add_argument('--model', default='x500_mono_cam_down_0', help='Gazebo model name for the ground-truth pose')
    ap.add_argument('--timeout', type=float, default=0.0, help='s for the whole run (default 480 per leg)')
    args = ap.parse_args()
    rclpy.init()
    node = BayFlight(args)
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    result = node.result
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if result == 'OK' else 1)


if __name__ == '__main__':
    main()
