#!/usr/bin/env python3
"""Drive every carriage around the ring at the same speed (synchronous orbit).

Run while the sim is up:  python3 sim/tools/orbit_demo.py [rad_per_s] [n_carriages]
Ctrl+C stops all carriages. Uses the system python3 (Gazebo's gz.transport bindings).
"""
import signal
import sys
import time

from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3
count = int(sys.argv[2]) if len(sys.argv) > 2 else 2

node = Node()
pubs = [node.advertise(f"/gantry/carriage_{i + 1}/cmd_vel", Double) for i in range(count)]
time.sleep(0.5)  # let publishers connect


def send(v):
    msg = Double()
    msg.data = v
    for p in pubs:
        p.publish(msg)


signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
print(f"orbiting {count} carriages at {speed} rad/s, Ctrl+C to stop")
try:
    while True:
        send(speed)
        time.sleep(0.2)
except KeyboardInterrupt:
    send(0.0)
    time.sleep(0.2)
    print("\nstopped")
