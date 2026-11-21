#!/usr/bin/env python3
"""gcs_check.py - the laptop as a minimal MAVLink GCS for the PX4 SITL on the box (over the tailnet).

Proves both directions of the link that sim/box/scripts/up.sh (box: ~/robolab-sim/scripts/up.sh) opens with GCS_IP set
(PX4 -> <this laptop>:14550, replies go back to the box on the port PX4 sent from):
  1. receive: HEARTBEAT from system 1 / component 1 (the autopilot);
  2. the "before" state: for --quiet seconds we do NOT send a GCS heartbeat, and record what PX4 reports
     (SYS_STATUS pre-arm bit, STATUSTEXT) - with NAV_DLL_ACT != 0 it must not be ready for takeoff yet;
  3. send: GCS HEARTBEAT at 1 Hz (MAV_TYPE_GCS), PARAM_REQUEST_READ NAV_DLL_ACT -> PARAM_VALUE,
     COMMAND_LONG MAV_CMD_REQUEST_MESSAGE(AUTOPILOT_VERSION) -> COMMAND_ACK + AUTOPILOT_VERSION;
  4. the "after" state: SYS_STATUS pre-arm bit set = PX4 passes its pre-arm checks with this GCS connected.
With --keep S it keeps sending GCS heartbeats for S more seconds (so the GCS-loss failsafe does not trigger
during a flight) and counts what it receives.

Not in the repo's pixi env on purpose (pymavlink is only needed on the laptop); run it with uv (https://docs.astral.sh/uv/, which
is not in the pixi env either; sim/record.sh stops early without it) in a throwaway env:
    uv run --no-project --with pymavlink python -I sim/gcs_check.py [--keep 400] [--out out/bay/gcs.json]
Exit 0 if 1 + 3 + 4 hold, else 1.
"""
import argparse
import json
import os
import struct
import sys
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil  # noqa: E402

PREARM = 0x10000000          # MAV_SYS_STATUS_PREARM_CHECK (onboard_control_sensors_*)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--listen', default='udpin:0.0.0.0:14550')
    ap.add_argument('--quiet', type=float, default=3.0, help='s without our heartbeat at the start')
    ap.add_argument('--timeout', type=float, default=60.0, help='s to wait for the first HEARTBEAT')
    ap.add_argument('--keep', type=float, default=0.0, help='keep the link alive this many s after the checks')
    ap.add_argument('--out', help='write the result as JSON here')
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.listen, source_system=255, source_component=190, dialect='common')
    res = dict(listen=a.listen, heartbeat=None, before={}, after={}, param=None, command_ack=None,
               autopilot_version=None, statustext=[], counts={})
    counts = {}
    t_start = time.time()

    def pump(until, send_hb, want=None):
        """Read until `until` (time) or until want(msg) is true; send our heartbeat at 1 Hz if send_hb."""
        last_hb = 0.0
        while time.time() < until:
            now = time.time()
            if send_hb and now - last_hb >= 1.0:
                m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = now
            msg = m.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            t = msg.get_type()
            if t == 'BAD_DATA':
                continue
            counts[t] = counts.get(t, 0) + 1
            if t == 'STATUSTEXT':
                res['statustext'].append([round(now - t_start, 1), msg.severity, msg.text])
            if want and want(msg):
                return msg
        return None

    # 1. PX4's heartbeat (PX4 starts sending to us as soon as the link exists; no GCS heartbeat needed)
    hb = pump(time.time() + a.timeout, False,
              lambda x: x.get_type() == 'HEARTBEAT' and x.get_srcSystem() == 1 and x.get_srcComponent() == 1)
    if hb is None:
        print('FAIL: no HEARTBEAT from system 1 within %.0f s on %s' % (a.timeout, a.listen))
        sys.exit(1)
    res['heartbeat'] = dict(after_s=round(time.time() - t_start, 2), from_addr=' '.join('%s:%s' % c for c in sorted(getattr(m, 'clients', ()))) or '?',
                            sys=hb.get_srcSystem(), comp=hb.get_srcComponent(), type=hb.type, autopilot=hb.autopilot,
                            base_mode=hb.base_mode, system_status=hb.system_status, mavlink_version=hb.mavlink_version)
    print('HEARTBEAT from sys %d comp %d (type %d, autopilot %d) after %.1f s, peer %s'
          % (hb.get_srcSystem(), hb.get_srcComponent(), hb.type, hb.autopilot, res['heartbeat']['after_s'],
             res['heartbeat']['from_addr']))

    # 2. before: no GCS heartbeat from us yet
    pump(time.time() + a.quiet, False, None)
    st = m.messages.get('SYS_STATUS')
    if st is not None:
        res['before'] = dict(prearm_ok=bool(st.onboard_control_sensors_health & PREARM))
    print('before our heartbeat: pre-arm ok = %s' % res['before'].get('prearm_ok'))

    # 3. send: heartbeat, parameter read, command
    deadline = time.time() + 20
    m.mav.param_request_read_send(1, 1, b'NAV_DLL_ACT', -1)
    pv = pump(deadline, True, lambda x: x.get_type() == 'PARAM_VALUE' and x.param_id.rstrip('\x00') == 'NAV_DLL_ACT')
    if pv is not None:
        v = pv.param_value
        if pv.param_type in (mavutil.mavlink.MAV_PARAM_TYPE_INT32, mavutil.mavlink.MAV_PARAM_TYPE_UINT32):
            v = struct.unpack('<i', struct.pack('<f', v))[0]   # PX4 sends integers byte-wise in the float field
        res['param'] = dict(id='NAV_DLL_ACT', value=v, type=pv.param_type)
    print('PARAM_VALUE NAV_DLL_ACT = %s' % (res['param'] and res['param']['value']))
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                            mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    got = {}

    def want_cmd(x):
        if x.get_type() == 'COMMAND_ACK' and x.command == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
            got['ack'] = x.result
        if x.get_type() == 'AUTOPILOT_VERSION':
            v = x.flight_sw_version
            got['ver'] = '%d.%d.%d (type %d)' % (v >> 24 & 0xff, v >> 16 & 0xff, v >> 8 & 0xff, v & 0xff)
        return 'ack' in got and 'ver' in got
    pump(time.time() + 10, True, want_cmd)
    res['command_ack'] = got.get('ack')
    res['autopilot_version'] = got.get('ver')
    print('COMMAND_ACK REQUEST_MESSAGE result = %s (0 = ACCEPTED); AUTOPILOT_VERSION = %s'
          % (res['command_ack'], res['autopilot_version']))

    # 4. after: PX4 should now pass its pre-arm checks (waits up to 15 s for the next SYS_STATUS that says so)
    ok = pump(time.time() + 15, True, lambda x: x.get_type() == 'SYS_STATUS'
              and bool(x.onboard_control_sensors_health & PREARM))
    res['after'] = dict(prearm_ok=ok is not None)
    print('with our heartbeat: pre-arm ok = %s' % res['after']['prearm_ok'])

    passed = res['heartbeat'] is not None and res['param'] is not None and res['command_ack'] == 0 \
        and res['autopilot_version'] is not None and res['after']['prearm_ok']
    res['ok'] = passed
    print('GCS CHECK %s' % ('OK' if passed else 'FAILED'), flush=True)
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        json.dump(res, open(a.out, 'w'), indent=1)

    # 5. keep the link alive (the flight runs meanwhile); stop with SIGINT/SIGTERM or after --keep s
    if a.keep > 0:
        print('keeping the GCS link for %.0f s' % a.keep, flush=True)
        c0 = dict(counts)
        try:
            pump(time.time() + a.keep, True, None)
        except KeyboardInterrupt:
            pass
        res['keep'] = {k: counts.get(k, 0) - c0.get(k, 0) for k in ('HEARTBEAT', 'SYS_STATUS', 'GLOBAL_POSITION_INT',
                                                                  'ATTITUDE', 'BATTERY_STATUS', 'STATUSTEXT')}
    res['counts'] = counts
    if a.out:
        json.dump(res, open(a.out, 'w'), indent=1)
    if res['statustext']:
        print('STATUSTEXT:', *('  %6.1f s  sev %d  %s' % tuple(s) for s in res['statustext'][-12:]), sep='\n')
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    import signal
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    main()
