#!/usr/bin/env python3
"""The controllers' FALLBACK and RE-ENGAGE paths (2026-12-11 control audit). None of these is on the nominal
flight path, so no gate or flight exercised them:

  1. "safe hover" must be a hover. The cascade's safe_hover() (the upset branch, a stale state, an exception, the
     ticks before the first outer package) and the safe controller's exception fallback were weight / 4 /
     max_thrust -- the FLAT throttle map -- on a plant whose thrust is quadratic in throttle: 27 % of the weight
     on the CAD airframe, 51 % on the plan aircraft. Checked against the plant's own static momentum thrust,
     on both airframe files.
  2. The outer solver must be feasible from a state outside its state box (pitch past +20 / -30 deg, |q| > 3,
     |vz| > 12): stage 0 was pinned to x0 AND boxed, so exactly the states a recovery starts from were infeasible.
  3. Outer.reset() must drop the previous engagement's request and any solve already running on it; idle() must
     stop a standby node from solving.
  4. A second engagement of the SAME process must latch the hover hold and the track origin where the aircraft
     is NOW (one real node on an isolated DDS domain, engaged at two places 800 m apart).

    ~/envs/isaac_env/bin/python3 tests/test_fallback_paths.py [--no-ros]
"""
import os
import re
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, ROOT)
from controller_path import controller_dir              # noqa: E402

PY = os.path.expanduser("~/envs/isaac_env/bin/python3")
CTRL = controller_dir()
PKG = os.path.join(CTRL, "px4_vtol_direct_actuator")
PLAN = os.path.join(PKG, "airframe_plan_A.cfg")
FAILS = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        FAILS.append(what)


PROBE = r"""
import math, sys, time, numpy as np
from px4_vtol_direct_actuator import nmpc_cascade_node as b
from px4_vtol_direct_actuator import nmpc_so3_transition_node as so3
from px4_vtol_direct_actuator import geometric_hover_node as gh
W = so3.M * so3.G
def static_thrust(mot):                      # the plant's momentum propeller at zero inflow, per rotor
    out = 0.0
    for j, t in enumerate(mot):
        tmax, d, j0, nmax, ct0 = b._prop(j >= 2)
        out += so3.RHO * d ** 2 * ct0 * (t * nmax * d) ** 2
    return out
print("SAFE_CASC %.4f" % (static_thrust(b.safe_hover()[0]) / W))
G = gh.Gains()
print("SAFE_GEO %.4f" % (static_thrust(gh.hover_throttles(G.mass, 9.81, G.max_thrust)) / (G.mass * 9.81)))
if "--solver" in sys.argv:
    n = b.OuterNMPC(); sched = b.n6.Schedule(V_cruise=16.0); D = math.radians
    def refs(v):
        return b.build_refs(sched, n.N, n.DT, 0.05, v, 16.0, 10.0, 30.0, False, 1.5, D(15), D(20), 35.0, None, 8.0, None)[0]
    for name, x0, v in (("inside", [0, 30, 16, 0, D(6.8), 0], 16.0), ("theta+25", [0, 30, 12, 0, D(25), 0], 12.0),
                        ("theta-33", [0, 30, 6, 0, D(-33), 0], 6.0), ("q+3.2", [0, 30, 12, 0, D(8), 3.2], 12.0),
                        ("vz-12.5", [0, 30, 16, -12.5, 0, 0], 16.0)):
        n.zsol = None
        if hasattr(n, "_uprev"): del n._uprev
        lb0 = n.lbx.copy()
        u, ok = n.solve(np.array(x0, float), refs(v))
        print("BOX %s %d %d" % (name, int(ok), int(np.array_equal(lb0, n.lbx))))
    o = b.Outer(n, sched, lambda m: None, hz=20.0)
    o.post([0, 30, 16, 0, D(6.8), 0], 16.0, 16.0, 10.0, 30.0)
    t0 = time.time()
    while o.get()[0] is None and time.time() - t0 < 20.0: time.sleep(0.01)
    had = o.get()[0] is not None
    o.reset(); time.sleep(0.4)                # the cruise request must not come back as a package
    pkg, _, _, solves = o.get()
    print("OUTER_RESET %d %d %d" % (int(had), int(pkg is None), solves))
    o.post([0, 30, 0, 0, 0, 0], 0.0, 16.0, 10.0, 30.0); time.sleep(0.4)
    s1 = o.get()[3]; o.idle(); time.sleep(0.15); s2 = o.get()[3]; time.sleep(0.4); s3 = o.get()[3]
    print("OUTER_IDLE %d %d %d" % (s1, s2, s3))
    o.stop()
"""


def offline(env_extra, solver):
    env = dict(os.environ, PYTHONPATH=CTRL + os.pathsep + os.environ.get("PYTHONPATH", ""), **env_extra)
    with tempfile.TemporaryDirectory() as tmp:           # CasADi leaves its JIT temporaries in the cwd
        r = subprocess.run([PY, "-c", PROBE] + (["--solver"] if solver else []), capture_output=True, text=True,
                           env=env, cwd=tmp, timeout=900)
    if r.returncode != 0:
        return None, r.stderr[-1500:]
    return r.stdout, ""


def part_offline():
    for name, env, solver in (("CAD airframe", {}, True),
                              ("plan aircraft", {"FSC_AIRFRAME_ID": PLAN, "VTOL_TANK_KG": "0.8"}, False)):
        out, err = offline(env, solver)
        if out is None:
            check(False, f"{name}: the probe ran ({err.strip()[-300:]})"); continue
        m = re.search(r"SAFE_CASC ([0-9.]+)", out); g = re.search(r"SAFE_GEO ([0-9.]+)", out)
        fc = float(m.group(1)) if m else float("nan"); fg = float(g.group(1)) if g else float("nan")
        check(abs(fc - 1.0) < 0.01, f"{name}: the cascade's safe_hover() delivers the weight ({100 * fc:.0f} %)")
        check(abs(fg - 1.0) < 0.01, f"{name}: the safe controller's exception fallback delivers the weight ({100 * fg:.0f} %)")
        if not solver:
            continue
        box = dict((a, (int(ok), int(same))) for a, ok, same in re.findall(r"BOX (\S+) (\d) (\d)", out))
        check(box.get("inside") == (1, 1), f"solver: a state inside the box solves on the unchanged bounds {box.get('inside')}")
        for k in ("theta+25", "theta-33", "q+3.2", "vz-12.5"):
            check(box.get(k, (0, 0)) == (1, 1), f"solver: feasible from {k} (outside the state box), bounds restored afterwards {box.get(k)}")
        m = re.search(r"OUTER_RESET (\d) (\d) (\d+)", out)
        check(bool(m) and m.group(1) == "1" and m.group(2) == "1" and m.group(3) == "0",
              f"Outer.reset(): the previous engagement's request does not come back as a package ({m.groups() if m else out[-200:]})")
        m = re.search(r"OUTER_IDLE (\d+) (\d+) (\d+)", out)
        check(bool(m) and int(m.group(1)) > 0 and int(m.group(3)) == int(m.group(2)),
              f"Outer.idle(): a standby node stops solving ({m.groups() if m else out[-200:]})")


RE_PROBE = r"""
import rclpy, time, math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from fsc_autopilot_ros2_msgs.msg import Mocap, PositionControllerReference
NS = "uav_9"; CID = "cascade"
rclpy.init(); n = Node("reengage_probe")
pm = n.create_publisher(Mocap, f"/{NS}/mocap", qos_profile_sensor_data)
ps = n.create_publisher(String, f"/{NS}/ground_station/active_controller", 10)
pr = n.create_publisher(PositionControllerReference, f"/{NS}/fsc_autopilot_ros2/position_controller/reference", 10)
got = []
n.create_subscription(String, f"/{NS}/{CID}/status", lambda m: got.append(m.data), 10)
def mocap(x, y, yaw):
    m = Mocap(); m.header.stamp = n.get_clock().now().to_msg()
    m.pose.position.x = x; m.pose.position.y = y; m.pose.position.z = 30.0
    m.pose.orientation.w = math.cos(yaw / 2); m.pose.orientation.z = math.sin(yaw / 2)
    return m
def ref(x, y):
    r = PositionControllerReference(); r.position.x = x; r.position.y = y; r.position.z = 30.0; return r
PH = [(3.0, (0.0, 0.0, 0.0), None, (800.0, 0.0)), (HOLD, (0.0, 0.0, 0.0), CID, (800.0, 0.0)),
      (3.0, (800.0, 0.0, math.pi / 2), "geometric", (800.0, 400.0)), (HOLD, (800.0, 0.0, math.pi / 2), CID, (800.0, 400.0))]
for i, (T, (x, y, yaw), act, tgt) in enumerate(PH):
    t0 = time.time(); k = 0; n0 = len(got)
    while time.time() - t0 < T:
        pm.publish(mocap(x, y, yaw))
        if k % 10 == 0:
            pr.publish(ref(*tgt))
            if act: ps.publish(String(data=act))
        rclpy.spin_once(n, timeout_sec=0.0); time.sleep(0.02); k += 1
    feed = [d for d in got[n0:] if d.startswith("mode=")]
    print(f"PHASE{i} {feed[-1] if feed else 'none'}")
n.destroy_node(); rclpy.shutdown()
"""


def reengage(settle_s):
    """One base cascade node on ROS_DOMAIN_ID 77 / namespace uav_9 (nothing a live stack uses), engaged at (0, 0)
    yaw 0, handed away, engaged again at (800, 0) yaw 90 with a new target. -> (last status of the 2nd engagement, log)."""
    tmp = tempfile.mkdtemp(prefix="reengage_")
    log = os.path.join(tmp, "node.log"); probe = os.path.join(tmp, "probe.py")
    with open(probe, "w") as f:
        f.write(RE_PROBE.replace("HOLD", "6.0"))
    src = f"export ROS_DOMAIN_ID=77; source {ROOT}/scripts/rosenv.sh 2>/dev/null; export ROS_DOMAIN_ID=77; cd {tmp}; "
    node = subprocess.Popen(["bash", "-c", src + f"exec {PY} {PKG}/nmpc_cascade_node.py --ros-args -p px4_ns:=uav_9 "
                             f"-p auto_arm:=false -p controller_id:=cascade -p active_at_start:=false -p vcruise:=16.0 -p ttr:=10.0 "
                             f"-p cruise_alt:=30.0 -p latency_s:=0.049 -p l1_on:=true -p settle_s:={settle_s}"],
                            stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True)
    try:
        t0 = time.time()
        while time.time() - t0 < 400.0 and "cascade up" not in open(log, errors="replace").read():
            if node.poll() is not None:
                return None, open(log, errors="replace").read()[-800:]
            time.sleep(1.0)
        r = subprocess.run(["bash", "-c", src + f"{PY} {probe}"], capture_output=True, text=True, timeout=120)
    finally:
        try:
            os.killpg(node.pid, 2); node.wait(10)
        except Exception:                                   # noqa: BLE001
            os.killpg(node.pid, 9)
    m = re.search(r"PHASE3 (.*)", r.stdout)
    return (m.group(1) if m else None), open(log, errors="replace").read()


def part_reengage():
    st, log = reengage(60.0)                                # the second engagement stays in its engage hover
    he = re.search(r"he=\(([-+0-9.]+),([-+0-9.]+)\)", st or "")
    held = [l for l in log.splitlines() if "HOVER HOLD at" in l]
    check(bool(he) and abs(float(he.group(1))) < 1.0 and abs(float(he.group(2))) < 1.0,
          f"re-engage: the hover hold latches where the aircraft is now (he={he.groups() if he else st})")
    check(len(held) == 2 and "(+800.0, +0.0) yaw +90" in held[-1], f"re-engage: 'HOVER HOLD at (+800.0, +0.0) yaw +90' logged ({held[-1][-60:] if held else 'none'})")
    st, log = reengage(1.0)                                 # both engagements settle: the straight mission's track
    ct = re.search(r"ct=([-+0-9.]+)", st or "")
    check(bool(ct) and "settled=1" in st and abs(float(ct.group(1))) < 1.0,
          f"re-engage: cross-track measured from the NEW engage point (ct={ct.group(1) if ct else st})")
    check("EXCEPTION" not in log, "re-engage: no loop exception")


if __name__ == "__main__":
    print("fallback thrust, solver feasibility, outer reset (offline)")
    part_offline()
    if "--no-ros" not in sys.argv:
        print("a second engagement of the same process (one node, isolated DDS domain)")
        part_reengage()
    print("\nALL PASS" if not FAILS else f"\n{len(FAILS)} FAILED:\n  " + "\n  ".join(FAILS))
    sys.exit(1 if FAILS else 0)
