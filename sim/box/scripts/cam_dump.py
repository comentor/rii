#!/usr/bin/env python3
"""cam_dump.py - save frames of a Gazebo camera straight from gz-transport (no ROS bridge) as PNG.

    GZ_PARTITION=sim python3 scripts/cam_dump.py <out.png> [--world bc] [--model x500_mono_cam_down_0] [--skip 5]

Runs with the APT python3 (gz.transport13 / gz.msgs10 bindings + PIL). scripts/simenv.sh sets GZ_PARTITION=sim;
when run by hand, export it (or `. scripts/simenv.sh`) first, else the camera of our world is invisible.
Skips the first --skip frames (the sensor's first frames can predate the scene), writes the next one, prints
its size, mean RGB and the sim time stamp. Exit 1 if no frame arrives within --timeout s.
"""
import argparse
import sys
import threading
import time

import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from PIL import Image as PImage


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--world', default='bc')
    ap.add_argument('--model', default='x500_mono_cam_down_0')
    ap.add_argument('--skip', type=int, default=5)
    ap.add_argument('--timeout', type=float, default=30.0)
    a = ap.parse_args()
    topic = '/world/%s/model/%s/link/camera_link/sensor/imager/image' % (a.world, a.model)
    got = {'n': 0}
    done = threading.Event()

    def on_img(m):
        got['n'] += 1
        if got['n'] <= a.skip or done.is_set():
            return
        arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        PImage.fromarray(arr.copy()).save(a.out)
        got['info'] = (m.width, m.height, m.pixel_format_type, arr.reshape(-1, 3).mean(0).round(1).tolist(),
                       m.header.stamp.sec + m.header.stamp.nsec * 1e-9)
        done.set()

    node = Node()
    if not node.subscribe(Image, topic, on_img):
        sys.exit('cannot subscribe to %s' % topic)
    t0 = time.time()
    if not done.wait(a.timeout):
        sys.exit('no frame on %s within %.0f s (%d seen)' % (topic, a.timeout, got['n']))
    w, h, fmt, mean, stamp = got['info']
    print('%s: %dx%d pixel_format %d, mean RGB %s, sim t %.2f s, after %.1f s' % (a.out, w, h, fmt, mean, stamp,
                                                                                 time.time() - t0))


if __name__ == '__main__':
    main()
