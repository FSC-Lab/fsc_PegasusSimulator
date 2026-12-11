#!/usr/bin/env python3
"""Is the plant's published attitude fresh every physics step? From a bag.

    source scripts/rosenv.sh
    ~/envs/isaac_env/bin/python3 scripts/ana_att_fresh.py ~/flight_bags/slosh/<bag_dir> [more bags ...]

Why. Until 2026-12-11 Vehicle.update_state read the quaternion from the USD stage, which PhysX writes back once per
RENDERED frame, while position, velocity and body rates came from PhysX every physics step. Every consumer of
state.attitude -- the aero's body velocity, the wind, the tank, the IMU and magnetometer, /uav_0/state/pose -> the
mocap -> every controller -- saw an attitude held for 16 ms at the default 60 Hz render and 100 ms at
SIM_RENDER_HZ=10. A force/moment balance (ana_force_model.py) cannot see it: plant and model share the stale attitude.

What it prints, from /uav_0/state/pose and /uav_0/state/twist:
  * the share of consecutive pose samples with an IDENTICAL quaternion while the body rotates faster than 3 deg/s
    (fresh: ~0 %; the USD read: 75 % at render 60, 96 % at render 10);
  * the attitude step per sample over |w| dt (fresh: median ~1; the USD read: median 0, the whole rotation of a
    rendered frame arriving in one sample);
  * the time between attitude changes in flight, and the attitude error just before each (= the size of the jump),
    by flight phase.
PEGASUS_ATT_SOURCE=usd on the launcher reproduces the old source for an A/B.
"""
import glob, sqlite3, sys
import numpy as np
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped, TwistStamped


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def analyse(bag_dir):
    db = glob.glob(bag_dir.rstrip("/") + "/*.db3")[0]
    cur = sqlite3.connect(db).cursor()
    topics = {name: tid for tid, name in cur.execute("select id, name from topics")}

    def rows(name, cls):
        return [deserialize_message(d, cls) for _, d in cur.execute(
            "select timestamp, data from messages where topic_id=? order by timestamp", (topics[name],))]

    po = rows("/uav_0/state/pose", PoseStamped)
    tw = rows("/uav_0/state/twist", TwistStamped)                 # body rates
    ti = rows("/uav_0/state/twist_inertial", TwistStamped)        # world velocity
    tp = np.array([stamp(m) for m in po])
    q = np.array([[m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w] for m in po])
    z = np.array([m.pose.position.z for m in po])
    tt = np.array([stamp(m) for m in tw])
    w = np.array([[m.twist.angular.x, m.twist.angular.y, m.twist.angular.z] for m in tw])
    tv = np.array([stamp(m) for m in ti])
    spd = np.linalg.norm(np.array([[m.twist.linear.x, m.twist.linear.y, m.twist.linear.z] for m in ti]), axis=1)

    ang = 2.0 * np.arccos(np.abs(np.sum(q[1:] * q[:-1], axis=1)).clip(0.0, 1.0))      # rad between samples
    dtp = np.diff(tp)
    wi = np.linalg.norm(np.column_stack([np.interp(tp[1:], tt, w[:, j]) for j in range(3)]), axis=1)
    mv = (wi > 0.05) & (dtp > 0)
    print(f"{bag_dir.rstrip('/').split('/')[-1]}: {len(tp)} pose samples, median dt {1e3 * np.median(dtp):.1f} ms")
    if mv.sum() < 10:
        print("   too few samples rotating faster than 3 deg/s to judge"); return
    same = ang[mv] < 1e-9
    ratio = ang[mv] / np.maximum(wi[mv] * dtp[mv], 1e-12)
    print(f"   rotating > 3 deg/s: {mv.sum()} samples; quaternion IDENTICAL to the previous sample in {100 * same.mean():.1f} %")
    print(f"   attitude step / (|w| dt): median {np.median(ratio):.2f}, p5 {np.percentile(ratio, 5):.2f}, p95 {np.percentile(ratio, 95):.2f}")

    chg = np.where(ang > 1e-9)[0]
    if len(chg) < 10:
        return
    hold = np.diff(tp[chg + 1]); jump = np.degrees(ang[chg[1:]])
    air = z[chg[1:] + 1] > 5.0
    if air.sum() < 10:
        print("   (never above 5 m: no in-flight figures)"); return
    print(f"   in flight, time between attitude changes: median {1e3 * np.median(hold[air]):.1f} ms, "
          f"p95 {1e3 * np.percentile(hold[air], 95):.1f}, max {1e3 * hold[air].max():.0f}")
    sp = np.interp(tp[chg[1:] + 1], tv, spd)
    for lo, hi, name in ((0, 3, "hover"), (3, 14, "corridor / back-transition"), (14, 99, "wing-borne")):
        k = air & (sp >= lo) & (sp < hi)
        if k.sum() > 5:
            print(f"   {name:27s} attitude change per update: median {np.median(jump[k]):.3f} deg, "
                  f"p99 {np.percentile(jump[k], 99):.2f}, max {jump[k].max():.2f}  (n {k.sum()})")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for b in sys.argv[1:]:
        analyse(b)
