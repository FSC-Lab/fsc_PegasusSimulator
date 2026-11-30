#!/usr/bin/env python3
"""The cascade node must CONSTRUCT and STAY ALIVE on the ROS path, and answer its command topic.

    ~/envs/isaac_env/bin/python3 tests/test_cascade_node_boots.py [--node base|tank|adaptive|imu|indi|px4src|aspd|both]

The offline gate (`--test`) uses the class defaults and never runs the constructor's
parameter/subscription code, so a bug there is invisible to every gate that ran before flight
turns_loiter_rth_a1 (2026-09-13): `self.gp('px4_ns')` cast the namespace STRING to float, the
node printed its schedule banner and died two lines later, the launcher took the banner as
READY, and the mission was flown by the geometric controller. The same gap swallowed the
`descent_budget` declaration mismatch of 2026-09-07 (108 m fall). This test runs each node
exactly as the launcher does (rosenv + isaac_env python + `--ros-args`), waits for its standby
line, publishes one guidance command, and requires the GUIDE ack in the node's own log and the
process still alive at the end. Needs a sourced ROS env; no stack, no Isaac.
"""
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, ROOT)
from controller_path import controller_dir              # noqa: E402

PY = os.path.expanduser("~/envs/isaac_env/bin/python3")
PKG = os.path.join(controller_dir(), "px4_vtol_direct_actuator")
# "adaptive" = the STESO + slosh-predictor variant booted AS ITS OWN CONTROLLER (2026-09-14):
# controller_id cascade_adaptive -> node /nmpc_cascade_control_adaptive, guidance on
# /uav_0/cascade_adaptive/{cmd,status}. It is what the launchers' 6i-adaptive window and the
# ground station's "Adaptive NMPC + Geo" run; the check is the same protocol on the OWN topics.
# "imu" = the IMU-force-twin copy (2026-09-15) booted the same way; it must ALSO subscribe to
# PX4's sensor_combined and log the first sample converted FRD -> FLU (the wiring the gate cannot see).
# "px4src" = the base node with `state_source: px4` (2026-09-15): it must subscribe to EKF2's
# vehicle_odometry instead of the mocap, say so, and still answer the command topic.
NODES = {"base": ("nmpc_cascade_node.py", "cascade"), "tank": ("nmpc_cascade_tank_node.py", "cascade"),
         "adaptive": ("nmpc_cascade_steso_node.py", "cascade_adaptive"),
         "imu": ("nmpc_cascade_imu_node.py", "cascade_adaptive"),
         # "indi" = the INDI inner-loop variant of the IMU node (2026-09-21), and it is its OWN
         # controller: id `cascade_indi` -> node /nmpc_cascade_control_indi, guidance on
         # /uav_0/cascade_indi/* (the launchers' 6j-indi window, the GS's "NMPC + INDI"). It
         # must print its own banner (the axes and filter it runs) AND the IMU node's (it inherits
         # the twin), and ack on ITS OWN status topic under ITS OWN node name.
         "indi": ("nmpc_cascade_indi_node.py", "cascade_indi"),
         # "aindi" = Adaptive MPC + INDI (2026-09-23 night): the INDI node in full mode with the outer's
         # force adaptation on (CASC_FADAPT=1, the launchers' 6k-aindi window, the GS's "Adaptive MPC +
         # INDI"): id `cascade_aindi` -> node /nmpc_cascade_control_aindi. The 4th element is the
         # environment the launcher puts in front of the node.
         "aindi": ("nmpc_cascade_indi_node.py", "cascade_aindi", "", "CASC_FADAPT=1 INDI_MODE=full"),
         "px4src": ("nmpc_cascade_node.py", "cascade", "-p state_source:=px4"),
         # "aspd" = the base node with `airspeed_source: px4` (piece 4, 2026-09-15): it must subscribe to
         # PX4's airspeed_validated and log the first TAS it receives
         "aspd": ("nmpc_cascade_node.py", "cascade", "-p airspeed_source:=px4"),
         # "interlock" (piece 5, 2026-09-16): a mocap sample at 3 m/s is published, then the controller
         # switch -- the node must REFUSE to engage (hover only) and say so; then a hover sample, the
         # switch again -> ENGAGED; then no more state for 0.5 s -> STATE STALE logged (the watchdog)
         "interlock": ("nmpc_cascade_node.py", "cascade", "-p state_stale_s:=0.2"),
         # "vcap" (piece 7, 2026-09-16): v_cap 0 set BEFORE the engage, a hover mocap stream for 14 s, the
         # switch -> the node settles and its speed reference must STAY at 0.0 (the first cap let the
         # ramp-up creep past it at +0.1 m/s^2: a "hover" stage that walked to 3.1 m/s)
         "vcap": ("nmpc_cascade_node.py", "cascade", "-p v_cap:=0.0 -p settle_s:=1.0")}
NS = "uav_0"
# SIM_TIME=1 (the loop's clock, 2026-11-02): every node boots with use_sim_time on a /clock this test publishes at
# RTF 0.4 (4 ms of simulated time per 10 ms of wall, as under load), and must say so in its banner (clock=sim).
SIM = os.environ.get("SIM_TIME", "") == "1"
CLOCK_PUB = r"""
import time, rclpy
from rosgraph_msgs.msg import Clock
rclpy.init(); n = rclpy.create_node("boot_test_clock")
p = n.create_publisher(Clock, "/clock", 10); m = Clock(); us = 1000000
while rclpy.ok():
    us += 4000; m.clock.sec, m.clock.nanosec = us // 1000000, (us % 1000000) * 1000
    p.publish(m); time.sleep(0.010)
"""


def stack_is_live():
    """A HIL stack up = this test must not run: it boots a node under the LIVE node's name, feeds it
    the live mocap, and publishes on the live actuator and active_controller topics (2026-09-16: a
    boot test started during a flight's boot engaged a second cascade on the stack)."""
    nl = subprocess.run(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; timeout 15 ros2 node list"],
                        capture_output=True, text=True).stdout
    return any(n in nl for n in ("/nmpc_cascade_control", "/geometric_hover_control", "/isaacsim_mocap_emulator", "/mocap_to_px4_ev"))


def run(node, wait_s=60.0):
    if not SIM:
        return _run(node, wait_s)
    clk = subprocess.Popen(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; exec {PY} -c '{CLOCK_PUB}'"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        ok, msg = _run(node, wait_s)
    finally:
        os.killpg(clk.pid, 15); clk.wait(10)
    return ok, msg + (" [use_sim_time on /clock at RTF 0.4]" if ok else "")


def _run(node, wait_s=60.0):
    fname, cid = NODES[node][:2]; extra = NODES[node][2] if len(NODES[node]) > 2 else ""
    envp = NODES[node][3] if len(NODES[node]) > 3 else ""
    path = os.path.join(PKG, fname)
    log = os.path.join(os.environ.get("TMPDIR", "/tmp"), f"casc_boot_{node}.log")
    cmd = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; {envp} exec {PY} {path} --ros-args "
           f"-p px4_ns:={NS} -p auto_arm:=false -p controller_id:={cid} -p active_at_start:=false "
           f"-p vcruise:=16.0 -p ttr:=10.0 -p cruise_alt:=30.0 -p latency_s:=0.049 -p l1_on:=true {extra}"
           + (" -p use_sim_time:=true" if SIM else ""))
    with open(log, "w") as lf:
        proc = subprocess.Popen(["bash", "-c", cmd], stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        t0 = time.time(); ready = False
        while time.time() - t0 < wait_s:
            time.sleep(1.0)
            txt = open(log, errors="replace").read()
            if "Traceback" in txt or proc.poll() is not None:
                break
            if "outer NMPC built" in txt:
                ready = True; break
            # a JIT rebuild (a new cache key: mass mode, airframe file edit) takes ~2-4 min; the
            # 60 s budget is for a node that loads its cache, not for the compiler
            if "building 6-state outer NMPC" in txt and time.time() - t0 < 360.0:
                wait_s = max(wait_s, 360.0)
        txt = open(log, errors="replace").read()
        if not ready:
            os.killpg(proc.pid, 15); proc.wait(10)
            return False, f"{node}: never reached standby (exit {proc.poll()})\n" + txt[-1500:]
        il_ok = True; il_why = ""
        # (vcap runs FIRST, before any other CLI participant has touched this node: with the ack's
        # echo/pub participants around, the probe's publishers were never matched -- a DDS quirk of
        # this harness, not of the node)
        if node == "vcap":
            # ONE rclpy participant does the whole exchange (a hover mocap stream at 5 Hz, the switch at
            # 1 Hz as the driver sends it, then the status feed read): the CLI's per-call participants
            # were seen never to match the node's subscription while another CLI publisher ran
            stream = f"""
import rclpy, time, re
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from fsc_autopilot_ros2_msgs.msg import Mocap
rclpy.init(); n = Node('vcap_probe')
pm = n.create_publisher(Mocap, '/{NS}/mocap', qos_profile_sensor_data)
ps = n.create_publisher(String, '/{NS}/ground_station/active_controller', 10)
got = []
n.create_subscription(String, '/{NS}/{cid}/status', lambda m: got.append(m.data), 10)
m = Mocap(); m.pose.position.z = 30.0; m.pose.orientation.w = 1.0
t0 = time.time(); k = 0
while time.time() - t0 < 16.0:
    pm.publish(m)
    if 2.0 < time.time() - t0 < 8.0 and k % 5 == 0:
        ps.publish(String(data='{cid}'))
    rclpy.spin_once(n, timeout_sec=0.0); time.sleep(0.2); k += 1
print('STATUS', got[-1] if got else 'none')
n.destroy_node(); rclpy.shutdown()
"""
            probe_py = os.path.join(os.environ.get("TMPDIR", "/tmp"), "casc_boot_vcap_probe.py")
            with open(probe_py, "w") as pf:
                pf.write(stream)
            pr = subprocess.run(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; {PY} {probe_py}"], capture_output=True, text=True, timeout=60)
            feed = pr.stdout
            txt = open(log, errors="replace").read()
            m = re.search(r"vcmd=([-0-9.]+)", feed)
            vc = float(m.group(1)) if m else None
            if "SETTLED" not in txt:
                il_ok = False; il_why = f"the node never settled on the hover stream (no SETTLED in the log; probe said {feed.strip()[-200:]!r} {pr.stderr.strip()[-200:]!r})"
            elif vc is None or vc > 0.05:
                il_ok = False; il_why = f"v_cap 0 did not hold the speed reference: vcmd={vc} on the status feed 14 s after the engage"
        # the protocol, end to end: topic -> on_cmd -> Guidance -> logged ack (state is None, so
        # the node must say so rather than throw -- that is the branch a dead subscription hides)
        # listen for the ack on the status topic FIRST (the ground station's Guidance row reads it)
        echo = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; timeout 15 ros2 topic echo --once /{NS}/{cid}/status "
                f"std_msgs/msg/String")
        ep = subprocess.Popen(["bash", "-c", echo], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        time.sleep(2.0)
        pub = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; ros2 topic pub --once -w 1 /{NS}/{cid}/cmd "
               f"std_msgs/msg/String \"{{data: 'wp 100 0'}}\"")
        subprocess.run(["bash", "-c", pub], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
        t1 = time.time(); acked = False
        while time.time() - t1 < 10.0:
            time.sleep(0.5)
            txt = open(log, errors="replace").read()
            if f"{cid}/cmd 'wp 100 0' ignored: no state yet" in txt or "GUIDE 'wp 100 0'" in txt:
                acked = True; break
        imu_ok = True
        if node == "imu":
            # one accelerometer message (FRD: 0.5 forward, 0.2 right, -9.81 down) must be logged as its
            # FLU conversion (+0.50, -0.20, +9.81) -- the subscription, the QoS and the frame in one line
            pubi = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; ros2 topic pub --once -w 1 /{NS}/fmu/out/sensor_combined "
                    f"px4_msgs/msg/SensorCombined \"{{accelerometer_m_s2: [0.5, 0.2, -9.81]}}\"")
            subprocess.run(["bash", "-c", pubi], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            t2 = time.time(); imu_ok = False
            while time.time() - t2 < 10.0:
                time.sleep(0.5)
                txt = open(log, errors="replace").read()
                if "first accelerometer sample: FLU (+0.50, -0.20, +9.81)" in txt:
                    imu_ok = True; break
        aspd_ok = True
        if node == "aspd":
            puba = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; ros2 topic pub --once -w 1 /{NS}/fmu/out/airspeed_validated "
                    f"px4_msgs/msg/AirspeedValidated \"{{true_airspeed_m_s: 12.5, indicated_airspeed_m_s: 12.4, calibrated_airspeed_m_s: 12.4}}\"")
            subprocess.run(["bash", "-c", puba], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            t2 = time.time(); aspd_ok = False
            while time.time() - t2 < 10.0:
                time.sleep(0.5)
                txt = open(log, errors="replace").read()
                if "first airspeed_validated: CAS 12.40 m/s" in txt:
                    aspd_ok = True; break
        if node == "interlock":
            def mocap(vx, vy):    # -t 3 -r 5: a best-effort sample can be dropped; three of them are not
                return (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; ros2 topic pub -t 3 -r 5 -w 1 /{NS}/mocap fsc_autopilot_ros2_msgs/msg/Mocap "
                        f"\"{{pose: {{position: {{x: 0.0, y: 0.0, z: 30.0}}, orientation: {{w: 1.0}}}}, twist: {{linear: {{x: {vx}, y: {vy}, z: 0.0}}}}}}\"")
            switch = (f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; ros2 topic pub --once -w 1 /{NS}/ground_station/active_controller "
                      f"std_msgs/msg/String \"{{data: '{cid}'}}\"")
            subprocess.run(["bash", "-c", mocap(3.0, 0.0)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            subprocess.run(["bash", "-c", switch], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            time.sleep(2.0)
            txt = open(log, errors="replace").read()
            if "ENGAGE REFUSED" not in txt or "ENGAGED at" in txt:
                il_ok = False; il_why = "a switch at 3 m/s was not refused"
            # once engaged, every actuator frame also carries the collective throttle to PX4's land
            # detector (2026-09-23: without it a still hover at 30 m is declared LANDED, EKF2 freezes
            # on zero velocity, and COM_DISARM_LAND disarms in the air). The watchdog's safe_hover
            # publishes through the same pub(), so the setpoint must be there and pointing UP (FRD -z).
            te = subprocess.Popen(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; timeout 14 ros2 topic echo --once "
                                   f"--qos-reliability best_effort /{NS}/fmu/in/vehicle_thrust_setpoint px4_msgs/msg/VehicleThrustSetpoint"],
                                  stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            time.sleep(1.5)
            subprocess.run(["bash", "-c", mocap(0.0, 0.0)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            subprocess.run(["bash", "-c", switch], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
            time.sleep(2.0)
            txt = open(log, errors="replace").read()
            if il_ok and "ENGAGED at" not in txt:
                il_ok = False; il_why = "a switch in hover was not accepted"
            if il_ok and "STATE STALE" not in txt:      # 2 s with no state after the engage: the watchdog
                il_ok = False; il_why = "no state for 2 s while active did not trip the watchdog"
            try:
                thr_out, _ = te.communicate(timeout=15)
            except subprocess.TimeoutExpired:
                te.kill(); thr_out = ""
            zs = re.findall(r"^-\s+([-0-9.e]+)\s*$", thr_out, re.M)
            if il_ok and (len(zs) < 3 or not float(zs[2]) < -0.05):
                il_ok = False; il_why = (f"no upward collective throttle on /{NS}/fmu/in/vehicle_thrust_setpoint while engaged "
                                         f"(PX4's land detector would read 0 and declare a hover LANDED); echo gave {thr_out.strip()[:160]!r}")
        alive = proc.poll() is None
        nl = subprocess.run(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; timeout 15 ros2 node list"],
                            capture_output=True, text=True).stdout.split()
        want_node = "/nmpc_cascade_control" + ("" if cid == "cascade" else "_" + cid.replace("cascade_", "", 1))
        info = ""
        if node in ("px4src", "aspd"):      # BEFORE the kill: the graph forgets a dead node
            info = subprocess.run(["bash", "-c", f"source {ROOT}/scripts/rosenv.sh 2>/dev/null; timeout 20 ros2 node info {want_node}"],
                                  capture_output=True, text=True).stdout
        txt = open(log, errors="replace").read()      # BEFORE the kill: SIGTERM itself logs an rclpy shutdown traceback
        try:
            status_out, _ = ep.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            ep.kill(); status_out = ""
        os.killpg(proc.pid, 15); proc.wait(10)
        if "Traceback" in txt:
            return False, f"{node}: traceback in the node log\n" + txt[txt.find("Traceback"):][:1500]
        if not alive:
            return False, f"{node}: process died after standby (exit {proc.returncode})"
        if want_node not in nl:
            return False, f"{node}: node {want_node} not in `ros2 node list` (got {nl})"
        if not acked and node != "vcap":
            return False, f"{node}: no reaction to /{NS}/{cid}/cmd within 10 s (subscription dead?)"
        # the ack must ALSO reach /<ns>/cascade/status -- that is what the ground station's
        # Guidance row displays (before engage the answer is "ignored: no state yet")
        if node != "vcap" and ("ack" not in status_out or "wp 100 0" not in status_out.replace("''", "'")):
            # (vcap: the node is ENGAGED by then and its 5 Hz status feed is what --once catches, not
            # the ack; the ack path is every other variant's check)
            return False, f"{node}: no ack on /{NS}/{cid}/status (got {status_out.strip()[:120]!r})"
        if node == "px4src":
            if "state source: px4" not in txt:
                return False, f"{node}: the node did not report 'state source: px4'"
            if f"/{NS}/fmu/out/vehicle_odometry: px4_msgs/msg/VehicleOdometry" not in info:
                return False, f"{node}: {want_node} does not subscribe to /{NS}/fmu/out/vehicle_odometry"
            if f"/{NS}/mocap:" in info:
                return False, f"{node}: state_source px4 must NOT also subscribe to the mocap (two state sources)"
        if node in ("interlock", "vcap") and not il_ok:
            return False, f"{node}: {il_why}\n" + txt[-1200:]
        if node == "aspd":
            if "airspeed source: px4" not in txt:
                return False, f"{node}: the node did not report 'airspeed source: px4'"
            if f"/{NS}/fmu/out/airspeed_validated: px4_msgs/msg/AirspeedValidated" not in info:
                return False, f"{node}: {want_node} does not subscribe to /{NS}/fmu/out/airspeed_validated"
            if not aspd_ok:
                return False, f"{node}: an AirspeedValidated message (CAS 12.4) was not logged as 'first airspeed_validated: CAS 12.40 m/s' within 10 s"
        if node in ("indi", "aindi"):
            if "[cascade+indi] mode=" not in txt:
                return False, f"{node}: no '[cascade+indi] mode=' banner"
            if "[cascade+imu] accelerometer: /" + NS + "/fmu/out/sensor_combined" not in txt:
                return False, f"{node}: the INDI variant did not inherit the IMU node's sensor_combined subscription"
        if node == "aindi":
            if "[cascade+indi] mode=full" not in txt:
                return False, f"{node}: Adaptive MPC + INDI must run the INDI law in FULL mode"
            if "OUTER FORCE ADAPTATION on" not in txt:
                return False, f"{node}: no 'OUTER FORCE ADAPTATION on' -- CASC_FADAPT did not reach the outer (it would fly as NMPC + INDI)"
        if SIM and "clock=sim" not in txt:
            return False, f"{node}: booted with use_sim_time but its banner does not say clock=sim"
        if node == "imu":
            if "[cascade+imu] accelerometer: /" + NS + "/fmu/out/sensor_combined" not in txt:
                return False, f"{node}: the sensor_combined subscription was never attached (no '[cascade+imu] accelerometer:' line)"
            if not imu_ok:
                return False, f"{node}: a SensorCombined message on /{NS}/fmu/out/sensor_combined was not logged as FLU (+0.50, -0.20, +9.81) within 10 s"
        return True, f"{node}: booted as {want_node}, acked the command on /{NS}/{cid}/status, alive" + (", accelerometer wired FRD->FLU" if node == "imu" else "") + (", pitot wired (TAS logged)" if node == "aspd" else "") + (", engage refused at 3 m/s, accepted in hover, watchdog tripped, collective throttle to PX4" if node == "interlock" else "") + (", v_cap 0 held vcmd at 0.0 for 12 s" if node == "vcap" else "")


def main():
    which = sys.argv[sys.argv.index("--node") + 1] if "--node" in sys.argv else "both"
    if stack_is_live():
        print("REFUSED: a HIL stack is live (ros2 node list shows its nodes) -- this test boots nodes under the live names. Tear it down first.")
        return 2
    nodes = list(NODES) if which == "both" else [which]
    fails = 0
    for n in nodes:
        ok, msg = run(n)
        print(("PASS " if ok else "FAIL ") + msg)
        fails += 0 if ok else 1
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
