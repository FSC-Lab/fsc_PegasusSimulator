#!/usr/bin/env python3
"""One long-lived reader of /clock and the mocap for fly_slosh_mission.sh on a SIM_TIME=1 stack.

    /usr/bin/python3 scripts/loop_watch.py <status file> [ns]

Writes '<sim s> <x> <y> <z> <wall s>' to the status file twice a second (atomically, by rename) until killed.
Why: the mission script used to ask with `ros2 topic echo --once` -- a new DDS participant every 1-12 s -- and
participants coming and going while the loop flies were found to block the stack's writers for ~0.33-2 s (Isaac's
/clock and state publishers, the mocap emulator; 2026-11-02). A 0.35 s mocap gap trips the cascade's stale-state
interlock (rotors up), which crashed one flight in the transition corridor. This is ONE participant for the run.
Both subscriptions are best-effort: nothing on the loop ever waits for this reader.
"""
import os
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from fsc_autopilot_ros2_msgs.msg import Mocap


def main():
    out = sys.argv[1]
    ns = sys.argv[2] if len(sys.argv) > 2 else "uav_0"
    rclpy.init()
    n = Node("loop_watch")
    st = {"sim": float("nan"), "p": None}
    n.create_subscription(Clock, "/clock", lambda m: st.__setitem__("sim", m.clock.sec + m.clock.nanosec * 1e-9),
                          qos_profile_sensor_data)
    n.create_subscription(Mocap, f"/{ns}/mocap",
                          lambda m: st.__setitem__("p", (m.pose.position.x, m.pose.position.y, m.pose.position.z)),
                          qos_profile_sensor_data)
    last = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.time() - last >= 0.5:
                last = time.time()
                p = st["p"]
                xyz = " ".join(f"{v:.4f}" for v in p) if p else "nan nan nan"
                with open(out + ".tmp", "w") as f:
                    f.write(f"{st['sim']:.3f} {xyz} {last:.3f}\n")
                os.replace(out + ".tmp", out)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
