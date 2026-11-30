"""The simulator's clock for the rest of the loop -- SIM_TIME=1 (opt-in; unset = the wall clock, as always).

The physics advances in simulated time, and so does PX4 SITL: its lockstep scheduler sets its clock from
HIL_SENSOR.time_usec, which the PX4 MAVLink backend accumulates from the physics dt. Every ROS node, the mocap
emulator and the flight drivers ran on the wall clock instead, so whenever Isaac ran below real time they saw a
plant in slow motion -- and acted 1/RTF too fast on it (2026-11-02 audit: RTF 0.32-0.45 under load, ramps 2.6x
steeper in plant time, observers reading -(1 - RTF) of the commanded moment as a disturbance).

With SIM_TIME=1 that SAME microsecond count is the time of the whole loop: the ROS 2 backend publishes it as
/clock every physics step and stamps its messages with it (so ROS time == PX4's hrt_absolute_time(), and a
ROS stamp means the same instant on both sides of the DDS bridge), and the HIL backend's watchdogs run on it.
Without SIM_TIME every caller gets exactly the clock it read before.
"""
import os
import time

ENABLED = os.environ.get("SIM_TIME", "").strip() == "1"
_time_us = 0


def advance(time_us):
    """The PX4 backend, once per physics step, with the time_usec it has just sent PX4."""
    global _time_us
    _time_us = int(time_us)


def time_us():
    return _time_us


def now():
    """Seconds, for durations: simulated under SIM_TIME=1, time.monotonic() otherwise (exactly as before)."""
    return _time_us * 1e-6 if ENABLED else time.monotonic()
