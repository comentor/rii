#!/usr/bin/env python3
"""mag_fix.py - generate an x500_base model WITHOUT Gazebo's magnetometer; PX4's sensor_mag_sim replaces it.

    python3 scripts/mag_fix.py <out_models_dir>        -> writes <out_models_dir>/x500_base/, prints its path

Why: gz-sim 8 (Harmonic) plus PX4 v1.17's GZBridge give PX4 a wrong magnetic field.
  - gz-sim 8 computes the field from its own table (spherical coordinates always set: px4-rc.gzsim sends
    PX4_HOME_*) and ignores the world SDF <magnetic_field>. By default it puts the NED components on its ENU axes.
  - GZBridge maps the sensor's body vector to FRD as (-y, -x, z) (gz-sim PR 2460, "weird left handed coordinate
    system"). That map has determinant -1: it is a mirror, not a rotation.
  - Level, the result is the true field with the declination flipped. PX4's heading is then off by a constant
    2 x declination (bc / Nanaimo: 31 deg). Measured on the box on 2026-11-19: PX4 yaw 121.5 deg for a drone facing
    east (90 deg). Every EKF check passed.
  - Tilted, it is worse. A mirror in the body frame acts like roll and pitch with the wrong sign, so the strong
    vertical field part (bc: inclination 70 deg) leaks into the horizontal: 0.2 G at 15 deg of tilt, against a
    horizontal field of 0.18 G.
  - The first fix (2026-11-19) yawed the gz sensor by 2 x declination. That is exact when level. In the automated
    bc flight (8-9 m/s cruise) the EKF's measured inclination then went from 70 to 81-87 deg. Its in-flight
    magnetometer states absorbed the error (mag_B z to its 0.5 G limit, earth field z to -0.1 G), and after
    landing preflight failed with "heading estimate not stable".
  - No fixed sensor pose can undo a mirror, so the fix has to leave Gazebo.
Fix: drop the gz magnetometer and set SENS_EN_MAGSIM=1. PX4's own sensor_mag_sim then generates the field from
GZBridge's ground-truth attitude and position and PX4's world magnetic model, the same model its EKF expects.
The field is consistent at every attitude, and the declination is right by construction. sensor_mag_sim uses the
same device id (197388) as the gz magnetometer, so CAL_MAG0_ID from the airframe still matches.
up.sh and add_vehicle.sh pass PX4_PARAM_SENS_EN_MAGSIM=1 whenever the running gz server has this model directory
on its resource path (sim_magsim in simenv.sh), else 0. The parameter persists in parameters.bson, so every run
sets it explicitly.

Output: <out_models_dir>/x500_base/ = PX4's x500_base minus its <sensor type="magnetometer"> block. Meshes,
materials and thumbnails are symlinks to PX4's. up.sh puts <out_models_dir> FIRST on GZ_SIM_RESOURCE_PATH, so
every model://x500_base include of that gz server (x500, x500_mono_cam_down, ...) resolves to it.
Runs with the APT python3 (stdlib only).
"""
import os
import re
import sys

PX4 = os.path.expanduser(os.environ.get('PX4_DIR', '~/PX4-Autopilot'))
MODELS = os.environ.get('PX4_GZ_MODELS', os.path.join(PX4, 'Tools/simulation/gz/models'))
SENSOR_RX = re.compile(r'[ \t]*<sensor name="magnetometer_sensor" type="magnetometer">.*?</sensor>[ \t]*\n', re.S)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__.split('\n\n')[1])
    out = sys.argv[1]
    src_dir = os.path.join(MODELS, 'x500_base')
    sdf = open(os.path.join(src_dir, 'model.sdf')).read()
    sdf, n = SENSOR_RX.subn('      <!-- robolab mag_fix.py: gz magnetometer removed, PX4 sensor_mag_sim instead -->\n',
                            sdf)
    if n != 1:
        sys.exit('mag_fix: magnetometer_sensor found %d times in %s/model.sdf (expected 1)' % (n, src_dir))
    dst = os.path.join(out, 'x500_base')
    os.makedirs(dst, exist_ok=True)
    for name in os.listdir(src_dir):
        p = os.path.join(dst, name)
        if name == 'model.sdf':
            continue
        if os.path.islink(p) or os.path.exists(p):
            if os.path.islink(p) and os.readlink(p) == os.path.join(src_dir, name):
                continue
            os.remove(p)
        os.symlink(os.path.join(src_dir, name), p)
    tmp = os.path.join(dst, 'model.sdf.tmp')
    open(tmp, 'w').write(sdf)
    os.replace(tmp, os.path.join(dst, 'model.sdf'))
    print(dst)


if __name__ == '__main__':
    main()
