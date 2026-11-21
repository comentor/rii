#!/usr/bin/env python3
"""rerun_bay.py - the flight in our world (env ROBOLAB_WORLD: bc, see baylib) in Rerun 0.42 (rclpy + rerun-sdk).
(bc: run on the box since 2026-11-20.)

Logs: the terrain (textured Mesh3D + a 2D map image), the sea, both hub pads with their AprilTags, the drone
position and track (3D and on the map), battery, height above the sea, height above the terrain, speed, and the
down camera frames (JPEG). Streams over gRPC on 0.0.0.0:<port> (default 9876) and at the same time writes a copy
to an .rrd on the box.

On the laptop:  pixi run rerun --connect rerun+http://box:9876/proxy        (viewer)
             pixi run rerun --save out/bay-flight.rrd rerun+http://box:9876/proxy    (record, see sim/record.sh)

Run on the box:  pixi run python rerun_bay.py [--port 9876] [--save logs/bay-flight-box.rrd]
Stop with SIGINT/SIGTERM: flushes, waits --drain seconds for connected viewers, exits.
"""
import argparse
import math
import os
import signal
import time

import numpy as np
import rclpy
import rerun as rr
from PIL import Image as PILImage
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from px4_msgs.msg import BatteryStatus, VehicleLocalPosition

from baylib import WORLD_DIR, Bay

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
HERE = os.path.dirname(os.path.abspath(__file__))
MAP_PX = 512
MESH_SIDE = 128                                      # mesh cells per side (bay: a fixed grid of samples)


def log_static_world(bay):
    size = bay.size
    tex = os.path.dirname(os.path.join(WORLD_DIR, bay.meta['heightmap']['png']))   # the terrain model's textures/
    albedo = bay.meta['albedo']['file']
    rr.log('world', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    # terrain mesh: 129 x 129 vertices of the heightmap, textured with the same albedo Gazebo uses
    st = max(1, (bay.terrain.shape[0] - 1) // MESH_SIDE)
    t = bay.terrain[::st, ::st]
    n = t.shape[0]
    g = np.linspace(0.0, size, n)
    xx, yy = np.meshgrid(g, g)                       # row 0 = south
    verts = np.stack([xx, yy, t], -1).reshape(-1, 3).astype(np.float32)
    uv = np.stack([xx / size, 1.0 - yy / size], -1).reshape(-1, 2).astype(np.float32)  # texture row 0 = north
    idx = np.arange(n * n).reshape(n, n)
    a, b, c, d = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
    tris = np.concatenate([np.stack([a, b, d], -1).reshape(-1, 3), np.stack([a, d, c], -1).reshape(-1, 3)]).astype(np.uint32)
    alb = PILImage.open(os.path.join(WORLD_DIR, albedo))
    alb.draft('RGB', (1024, 1024))                   # a JPEG (bc, 8192 px) decodes at 1/8 scale; a PNG ignores it
    alb = alb.convert('RGB')
    rr.log('world/terrain', rr.Mesh3D(vertex_positions=verts, triangle_indices=tris, vertex_texcoords=uv,
                                      albedo_texture=np.asarray(alb.resize((1024, 1024)))), static=True)
    s3 = 3 * size
    sz = 0.0 if bay.meta['heightmap']['sea_floor_m'] < 0 else -0.3    # bc: the terrain IS the water at z = 0
    sea = np.array([[size / 2 - s3 / 2, size / 2 - s3 / 2, sz], [size / 2 + s3 / 2, size / 2 - s3 / 2, sz],
                    [size / 2 + s3 / 2, size / 2 + s3 / 2, sz], [size / 2 - s3 / 2, size / 2 + s3 / 2, sz]], np.float32)
    rr.log('world/sea', rr.Mesh3D(vertex_positions=sea, triangle_indices=[[0, 1, 2], [0, 2, 3]],
                                  albedo_factor=[26, 84, 133, 255]), static=True)
    # pads + tags
    for p in bay.pads.values():
        x, y = p['center_m']
        top, bot = p['top_z_m'], p['bottom_z_m']
        h = p['size_m'] / 2
        rr.log('world/pads/%s' % p['name'], rr.Boxes3D(centers=[[x, y, (top + bot) / 2]], half_sizes=[[h, h, (top - bot) / 2]],
                                                         colors=[[140, 140, 140]], labels=['%s  tag36h11 id %d' % (p['name'], p['tag_id'])]),
               static=True)
        tag = np.asarray(PILImage.open(os.path.join(tex, 'tag36h11_%05d.png' % p['tag_id'])).convert('RGB'))
        q = 1.8
        quad = np.array([[x - q, y - q, top + 0.02], [x + q, y - q, top + 0.02], [x + q, y + q, top + 0.02],
                         [x - q, y + q, top + 0.02]], np.float32)
        rr.log('world/pads/%s/tag' % p['name'], rr.Mesh3D(vertex_positions=quad, triangle_indices=[[0, 1, 2], [0, 2, 3]],
                                                           vertex_texcoords=[[0, 1], [1, 1], [1, 0], [0, 0]], albedo_texture=tag),
               static=True)
    # 2D map: same albedo, pixel (u, v) = (x / size, 1 - y / size) * MAP_PX
    rr.log('map/albedo', rr.Image(np.asarray(alb.resize((MAP_PX, MAP_PX)))), static=True)
    pts = [[p['center_m'][0] / size * MAP_PX, (1 - p['center_m'][1] / size) * MAP_PX] for p in bay.pads.values()]
    rr.log('map/pads', rr.Points2D(pts, radii=4, colors=[[255, 255, 255]], labels=list(bay.pads)), static=True)


class RerunBay(Node):
    def __init__(self, args):
        super().__init__('rerun_bay')
        self.bay = Bay()
        self.a = args
        self.track3, self.track2 = [], []
        self.last_pose_ts = 0
        self.last_track_log = 0.0
        self.frames = 0
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos, PX4_QOS)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status_v1', self.on_batt, PX4_QOS)
        self.create_subscription(Image, args.image_topic, self.on_image, qos_profile_sensor_data)
        log_static_world(self.bay)
        print('[rerun_bay] static world logged; streaming', flush=True)

    # ONE timeline, 'time' = wall clock (UTC). PX4 message timestamps arrive in the agent's clock (uXRCE-DDS
    # timesync -> unix epoch microseconds); camera frames carry Gazebo SIM time in header.stamp, a different
    # clock, so they are stamped with the receive time on this node's (system) clock instead. At RTF ~1 the
    # skew between the two is the transport latency (tens of ms).
    @staticmethod
    def set_px4_time(ts_us):
        rr.set_time('time', timestamp=ts_us * 1e-6)

    def on_lpos(self, m):
        if not (m.xy_valid and m.z_valid and m.xy_global):
            return
        if m.timestamp - self.last_pose_ts < 100_000:      # 10 Hz is plenty for the viewer
            return
        self.last_pose_ts = m.timestamp
        x, y, z = self.bay.to_world(m)
        g = float(self.bay.ground(x, y))
        self.set_px4_time(m.timestamp)
        rr.log('world/drone', rr.Points3D([[x, y, z]], radii=[2.0], colors=[[230, 60, 40]]))
        rr.log('telemetry/height_above_sea_m', rr.Scalars(z))
        rr.log('telemetry/height_above_terrain_m', rr.Scalars(z - g))
        rr.log('telemetry/terrain_m', rr.Scalars(g))
        rr.log('telemetry/speed_ms', rr.Scalars(math.sqrt(m.vx ** 2 + m.vy ** 2 + m.vz ** 2)))
        self.track3.append([x, y, z])
        self.track2.append([x / self.bay.size * MAP_PX, (1 - y / self.bay.size) * MAP_PX])
        now = time.monotonic()
        if now - self.last_track_log >= 1.0:
            self.last_track_log = now
            rr.log('world/track', rr.LineStrips3D([self.track3], colors=[[255, 210, 0]], radii=[0.6]))
            rr.log('map/track', rr.LineStrips2D([self.track2], colors=[[255, 210, 0]], radii=[1.0]))

    def on_batt(self, m):
        self.set_px4_time(m.timestamp)
        rr.log('telemetry/battery_pct', rr.Scalars(m.remaining * 100.0))
        rr.log('telemetry/battery_v', rr.Scalars(m.voltage_v))

    def on_image(self, m):
        if m.encoding not in ('rgb8', 'bgr8'):
            return
        arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        if m.encoding == 'bgr8':
            arr = arr[..., ::-1]
        rr.set_time('time', timestamp=self.get_clock().now().nanoseconds * 1e-9)
        rr.log('camera/down', rr.Image(arr).compress(jpeg_quality=self.a.jpeg))
        self.frames += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=9876)
    ap.add_argument('--save', default=os.path.join(HERE, 'logs', 'bay-flight-box.rrd'))
    ap.add_argument('--server-mem', default='512MiB', help='gRPC server buffer for late viewers')
    ap.add_argument('--image-topic', default='/cam_down/image')
    ap.add_argument('--jpeg', type=int, default=80)
    ap.add_argument('--drain', type=float, default=3.0)
    args = ap.parse_args()

    rr.init('robolab_bay')
    rr.set_sinks(rr.GrpcServerSink(port=args.port, server_memory_limit=args.server_mem), rr.FileSink(args.save))
    print('[rerun_bay] gRPC server on 0.0.0.0:%d (rerun+http://<box>:%d/proxy), file %s'
          % (args.port, args.port, args.save), flush=True)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    node = RerunBay(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    print('[rerun_bay] stopping: %d camera frames, %d track points' % (node.frames, len(node.track3)), flush=True)
    rr.log('world/track', rr.LineStrips3D([node.track3], colors=[[255, 210, 0]], radii=[0.6]))
    rr.get_global_data_recording().flush(timeout_sec=10.0)   # 0.42: no module-level rr.flush()
    time.sleep(args.drain)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
