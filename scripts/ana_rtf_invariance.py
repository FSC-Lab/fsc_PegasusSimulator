"""Score a flight in PLANT time, whatever clock the loop ran on -- the real-time-factor invariance test (2026-11-02).

    source scripts/rosenv.sh
    /usr/bin/python3 scripts/ana_rtf_invariance.py <bag> [<bag> ...] [--target 800,0] [--alt 30]

The plant's time is PX4's own clock (every /fmu/out timestamp): PX4 SITL is lockstepped to the physics, so it IS
simulated time in every mode. The bag's receive times are mapped onto it, so a wall-clock bag (SIM_TIME=0, where
a slow simulator compresses every controller timescale) and a simulated-clock bag (SIM_TIME=1) score on the
same axis. Per flight: the outcome, the plant-time duration of each phase, tracking RMS and peaks per phase, the
actuators judged by percentiles and by the longest CONTINUOUS stretch at the limit (not by one noisy sample), the
outer solver's failures, and the run's real-time factor (PX4 time over bag time; 1.00 for a sim-time bag).

Phases, from the switch history and the cascade's own status feed: climb (safe controller, before the engage),
hover (cascade engaged, speed command still 0), transition (speed commanded, rotors not yet at 88 deg), cruise
(rotors >= 88 deg, no decel), back-transition (decel until the handover), landing (safe controller after it).
"""
import argparse
import glob
import math
import re
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped, TwistStamped
from px4_msgs.msg import ActuatorMotors, ActuatorServos, BatteryStatus
from std_msgs.msg import String


def read(c, tid, topic, cls):
    if topic not in tid:
        return []
    return [(t * 1e-9, deserialize_message(d, cls))
            for t, d in c.execute("select timestamp, data from messages where topic_id=? order by timestamp", (tid[topic],))]


def euler(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, -pitch          # FLU about +y is nose-DOWN: report nose-up positive


def longest_run(t, mask):
    """Longest continuous stretch [s] over which mask holds."""
    best = cur = 0.0
    for k in range(1, len(t)):
        if mask[k] and mask[k - 1]:
            cur += t[k] - t[k - 1]; best = max(best, cur)
        else:
            cur = 0.0
    return best


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def score(bag, target, alt):
    c = sqlite3.connect(glob.glob(bag.rstrip("/") + "/*.db3")[0])
    tid = {n: i for i, n in c.execute("select id, name from topics")}
    bs = read(c, tid, "/uav_0/fmu/out/battery_status", BatteryStatus)
    tb = np.array([r[0] for r in bs]); tpx = np.array([r[1].timestamp * 1e-6 for r in bs])
    rtf = (tpx[-1] - tpx[0]) / (tb[-1] - tb[0])

    def plant(t):
        return np.interp(t, tb, tpx)

    st = read(c, tid, "/uav_0/state/pose", PoseStamped)
    tw = read(c, tid, "/uav_0/state/twist_inertial", TwistStamped)
    n = min(len(st), len(tw))
    ts = plant(np.array([r[0] for r in st[:n]]))
    P = np.array([[r[1].pose.position.x, r[1].pose.position.y, r[1].pose.position.z] for r in st[:n]])
    V = np.array([[r[1].twist.linear.x, r[1].twist.linear.y, r[1].twist.linear.z] for r in tw[:n]])
    RP = np.array([euler(r[1].pose.orientation) for r in st[:n]])
    spd = np.linalg.norm(V, axis=1)

    sw = [(plant(t), m.data) for t, m in read(c, tid, "/uav_0/ground_station/active_controller", String)]
    changes = []
    for t, v in sw:
        if not changes or changes[-1][1] != v:
            changes.append((t, v))
    t_eng = next((t for t, v in changes if v.startswith("cascade")), None)
    t_back = next((t for t, v in changes if t_eng is not None and t > t_eng and v == "geometric"), None)
    cid = next((v for t, v in changes if v.startswith("cascade")), "cascade")

    stat = []
    for t, m in read(c, tid, f"/uav_0/{cid}/status", String):
        d = dict(re.findall(r"(\w+)=([^\s|]+)", m.data.split("|")[0]))
        stat.append((plant(t), d))
    f = lambda d, k: float(re.sub(r"[^0-9.+-].*", "", d.get(k, "nan")) or "nan")     # noqa: E731
    tst = np.array([s[0] for s in stat])
    vcmd = np.array([f(s[1], "vcmd") for s in stat]); tilt = np.array([f(s[1], "tilt") for s in stat])
    decel = np.array([f(s[1], "decel") for s in stat])
    fails = stat[-1][1].get("fails", "?") if stat else "?"

    def first(cond, after):
        k = np.where(cond & (tst > after))[0]
        return float(tst[k[0]]) if len(k) else None
    t_tr = first(vcmd > 0.5, t_eng or 0.0)
    t_cr = first(tilt >= 88.0, t_tr or 1e18)
    t_bt = first(decel > 0.5, t_cr or 1e18)
    out = {"rtf": rtf}
    seg = lambda a, b: (ts >= a) & (ts < b) if a is not None and b is not None else np.zeros(len(ts), bool)  # noqa: E731
    out["hover_s"] = (t_tr - t_eng) if t_eng is not None and t_tr else float("nan")   # the engage hover (mission timing)
    out["transition_s"] = (t_cr - t_tr) if t_tr and t_cr else float("nan")
    out["cruise_s"] = (t_bt - t_cr) if t_cr and t_bt else float("nan")
    m = seg(t_tr, t_cr)
    out["tr_pitch_pk"] = float(np.degrees(RP[m, 1].max())) if m.any() else float("nan")
    out["tr_z_min"] = float(P[m, 2].min()) if m.any() else float("nan")
    m = seg(t_cr, t_bt)
    out["cr_z_rms"] = rms(P[m, 2] - alt)
    out["cr_V_rms"] = rms(spd[m] - np.interp(ts[m], tst, vcmd)) if m.any() else float("nan")
    out["cr_roll_rms"] = rms(np.degrees(RP[m, 0]))
    out["cr_y_rms"] = rms(P[m, 1] - target[1])
    m = seg(t_bt, t_back)
    out["bt_pitch_pk"] = float(np.degrees(RP[m, 1].max())) if m.any() else float("nan")
    out["bt_z_min"] = float(P[m, 2].min()) if m.any() else float("nan")
    k = np.where((ts > (t_bt or 1e18)) & (spd < 1.0))[0]          # the stop: may come just after the handover
    out["bt_stop_s"] = float(ts[k[0]] - t_bt) if len(k) and t_bt else float("nan")
    out["bt_stop_x"] = float(P[k[0], 0]) if len(k) else float("nan")
    # the deceleration profile: the controller's braking alone, before a mission script's hover-hold commands land
    for th, key in ((4.0, "bt_to4"), (2.0, "bt_to2")):
        k = np.where((ts > (t_bt or 1e18)) & (spd < th))[0]
        out[key] = float(ts[k[0]] - t_bt) if len(k) and t_bt else float("nan")
    # landing: the first ground contact after the handover (a recorder stopped at touchdown -- the slow runs
    # record ~0.1 s of plant time past it -- must not read as "not landed")
    k = np.where((ts > (t_back or 1e18)) & (P[:, 2] < 0.4))[0]
    if len(k):
        out["land_err"] = float(np.hypot(*(P[k[0], :2] - np.asarray(target))))
        out["landed"] = bool(abs(math.degrees(RP[k[0], 0])) < 30.0 and abs(V[k[0], 2]) < 1.5)
    else:
        out["land_err"], out["landed"] = float("nan"), False
    # actuators while the cascade flies
    mo = [(plant(t), np.array(msg.control[:4], float)) for t, msg in read(c, tid, "/uav_0/fmu/in/actuator_motors", ActuatorMotors)]
    sv = [(plant(t), np.array(msg.control[:5], float)) for t, msg in read(c, tid, "/uav_0/fmu/in/actuator_servos", ActuatorServos)]
    if t_eng is not None and t_back is not None:
        tm = np.array([x[0] for x in mo]); M = np.array([x[1] for x in mo])
        k = (tm >= t_eng) & (tm < t_back) & np.all(np.isfinite(M), axis=1)
        front, rear = M[k][:, :2].max(axis=1), M[k][:, 2:4].max(axis=1)
        out["front_p95"], out["front_p99"] = float(np.percentile(front, 95)), float(np.percentile(front, 99))
        out["rear_p99"] = float(np.percentile(rear, 99))
        out["front_sat_s"] = longest_run(tm[k], front >= 0.98)
        tsv = np.array([x[0] for x in sv]); S = np.array([x[1] for x in sv])
        k = (tsv >= t_eng) & (tsv < t_back) & np.all(np.isfinite(S), axis=1)
        out["elev_p99"] = float(np.percentile(np.abs(S[k][:, 3]), 99))
        out["elev_sat_s"] = longest_run(tsv[k], np.abs(S[k][:, 3]) >= 0.98)
    out["fails"] = fails
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--target", default="800,0")
    ap.add_argument("--alt", type=float, default=30.0)
    a = ap.parse_args()
    target = [float(v) for v in a.target.split(",")]
    cols = ["rtf", "landed", "land_err", "hover_s", "transition_s", "cruise_s", "tr_pitch_pk", "tr_z_min", "cr_z_rms", "cr_V_rms",
            "cr_roll_rms", "cr_y_rms", "bt_pitch_pk", "bt_z_min", "bt_to4", "bt_to2", "bt_stop_s", "bt_stop_x", "front_p95", "front_p99",
            "rear_p99", "front_sat_s", "elev_p99", "elev_sat_s", "fails"]
    print("bag\t" + "\t".join(cols))
    for b in a.bags:
        try:
            o = score(b, target, a.alt)
        except Exception as e:                  # noqa: BLE001 - a lost flight has phases that never happened
            print(b.rstrip("/").split("/")[-1] + f"\tscoring stopped: {type(e).__name__}: {e}")
            continue
        print(b.rstrip("/").split("/")[-1] + "\t" + "\t".join(
            (f"{o[k]:.3f}" if isinstance(o.get(k), float) else str(o.get(k, "-"))) for k in cols))


if __name__ == "__main__":
    main()
