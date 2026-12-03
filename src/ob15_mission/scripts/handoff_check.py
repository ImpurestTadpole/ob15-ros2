#!/usr/bin/env python
"""Handoff check for ob15_mission (runs in the lerobot env, no motion).

While the mission runner has released the hardware, open what a LeRobot rollout opens:
the head D435i (by serial) and both Feetech buses (by-id ports), and read from each.
Exit 0 only if every device opened and answered; nothing is written to any motor.
"""
import sys
import time

import pyrealsense2 as rs
import scservo_sdk as scs

CAMERA_SERIAL = "342222071125"
BUSES = {
    "bus1 (left arm + wheels)": ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE6086368-if00", range(1, 10)),
    "bus2 (right arm + head + lift)": ("/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14115755-if00", range(1, 10)),
}
ok = True

pipe, cfg = rs.pipeline(), rs.config()
cfg.enable_device(CAMERA_SERIAL)
cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
cfg.enable_stream(rs.stream.depth, 424, 240, rs.format.z16, 30)
try:
    t0 = time.time()
    pipe.start(cfg)
    for _ in range(30):
        pipe.wait_for_frames(3000)
    print(f"camera {CAMERA_SERIAL}: 30 framesets in {time.time() - t0:.1f}s", flush=True)
except Exception as exc:
    ok = False
    print(f"camera {CAMERA_SERIAL}: FAILED {exc}", flush=True)
finally:
    try:
        pipe.stop()
    except Exception:
        pass

for label, (port, ids) in BUSES.items():
    ph = scs.PortHandler(port)
    pk = scs.PacketHandler(0)
    if not ph.openPort() or not ph.setBaudRate(1_000_000):
        ok = False
        print(f"{label}: cannot open {port} (still held by ROS?)", flush=True)
        continue
    found = []
    for i in ids:
        _model, res, _err = pk.ping(ph, i)
        if res == scs.COMM_SUCCESS:
            found.append(i)
    ph.closePort()
    print(f"{label}: motors answering {found}", flush=True)
    ok &= len(found) == len(list(ids))

print("HANDOFF_CHECK", "OK" if ok else "FAILED", flush=True)
sys.exit(0 if ok else 1)
