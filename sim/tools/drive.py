#!/usr/bin/python3
"""Drive each robot around the ring at its OWN speed (independent control).

Run while the sim is up (from anywhere, with `python` or `python3`):
  python sim/tools/drive.py                  # speeds from config.yaml (robots.speeds)
  python sim/tools/drive.py 0.5 0 -0.3       # A, B, C speeds in rad/s (+ = counter-clockwise from above)
  python sim/tools/drive.py 0.3 0.3 0.3      # all the same speed = synchronous orbit

Robots without a speed stay still. Ctrl+C stops all of them.
Note: robots don't physically collide with each other yet, they pass through.
"""
import os
import signal
import sys
import time
from pathlib import Path

# Gazebo's Python bindings (gz.transport / gz.msgs) are installed for the system
# Python only. If we were started with another one (pyenv, venv), restart under it.
SYSTEM_PY = "/usr/bin/python3"
try:
    from gz.msgs10.double_pb2 import Double
    from gz.transport13 import Node
except ModuleNotFoundError:
    if os.path.realpath(sys.executable) != os.path.realpath(SYSTEM_PY) and os.path.exists(SYSTEM_PY):
        os.execv(SYSTEM_PY, [SYSTEM_PY, *sys.argv])
    raise SystemExit("Gazebo Python bindings not found: sudo apt install python3-gz-transport13 python3-gz-msgs10")

import yaml

cfg = yaml.safe_load((Path(__file__).resolve().parent.parent / "config.yaml").read_text())
count = int(cfg["robots"]["count"])
speeds = [float(s) for s in sys.argv[1:]] or [float(s) for s in cfg["robots"].get("speeds") or []]
speeds = (speeds + [0.0] * count)[:count]  # one speed per robot, missing = 0

node = Node()
pubs = [node.advertise(f"/gantry/carriage_{i + 1}/cmd_vel", Double) for i in range(count)]
time.sleep(0.5)  # let publishers connect


def send(values):
    for pub, v in zip(pubs, values):
        msg = Double()
        msg.data = v
        pub.publish(msg)


signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
print("  ".join(f"{chr(65 + i)}: {v:+.2f} rad/s" for i, v in enumerate(speeds)), "| Ctrl+C to stop")
try:
    while True:
        send(speeds)
        time.sleep(0.2)
except KeyboardInterrupt:
    send([0.0] * count)
    time.sleep(0.2)
    print("\nstopped")
