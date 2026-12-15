"""Listen-only CAN capture with a candleLight (gs_usb) adapter.

Usage: python scripts\\oem_capture.py <phase-name> <seconds> [bitrate]
Writes captures\\oem\\<phase-name>.csv (time_s, id, dlc, data). The adapter is
started in listen-only mode, so it never transmits or acknowledges frames.
"""
import os
import sys
import time

from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GsUsbFrame
from gs_usb.constants import GS_CAN_MODE_LISTEN_ONLY as GS_USB_MODE_LISTEN_ONLY

phase = sys.argv[1]
seconds = float(sys.argv[2])
bitrate = int(sys.argv[3]) if len(sys.argv) > 3 else 500000

devs = GsUsb.scan()
if not devs:
    sys.exit("No gs_usb device found")
dev = devs[0]
dev.set_bitrate(bitrate)
dev.start(GS_USB_MODE_LISTEN_ONLY)

out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "captures", "oem")
os.makedirs(out_dir, exist_ok=True)
path = os.path.join(out_dir, phase + ".csv")

count = 0
last = {}
start = time.time()
last_flush = 0
with open(path, "x") as f:
    f.write("time_s,id,dlc,data\n")
    f.flush()
    while time.time() - start < seconds:
        frame = GsUsbFrame()
        if not dev.read(frame, 100):
            continue
        t = time.time() - start
        data = bytes(frame.data[: frame.can_dlc]).hex(" ").upper()
        f.write(f"{t:.4f},{frame.can_id & 0x1FFFFFFF:03X},{frame.can_dlc},{data}\n")
        count += 1
        if t - last_flush >= 1:
            f.flush()
            last_flush = t
        if frame.can_id in (0x2C4, 0x54) and last.get(frame.can_id) != data:
            last[frame.can_id] = data
            print(f"{t:8.2f}s {frame.can_id & 0x1FFFFFFF:03X} {data}", flush=True)
dev.stop()
print(f"{phase}: {count} frames -> {path}")
