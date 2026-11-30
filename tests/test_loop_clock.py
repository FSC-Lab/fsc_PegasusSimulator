"""The loop's clock (2026-11-02): ONE switch, SIM_TIME=1, puts every process of the closed loop on the simulator's
clock (Isaac publishes /clock = the time PX4 runs on). Unset, every clock read is the wall-clock call it replaced.

    ~/envs/isaac_env/bin/python3 tests/test_loop_clock.py

1. LoopClock (the controller package): with no node / use_sim_time false it IS time.monotonic, time.perf_counter,
   the nominal period, the caller's own wall reading; with use_sim_time it reads the node's ROS clock, a periodic
   callback's dt is the clock's delta, a sample's time is its own stamp, sleep_until waits on the clock.
2. sim_clock (the simulator side, loaded by path): unset = time.monotonic; SIM_TIME=1 = the microseconds the PX4
   backend advanced it to (the HIL_SENSOR time_usec PX4 sets its own clock from).
3. No wall-clock read left in the converted loop code. A leftover time.monotonic()/perf_counter() where a duration
   decides behaviour is the defect the switch removes, and it would look like a controller fault. The few that
   stay are listed below with their reason (compute profiling, the offline gate's own timing, log throttles,
   the MAVLink heartbeat, the drivers' wall-clock wait for the first /clock).
4. The switch reaches every process: the C++ timers go through their factory, the launchers pass use_sim_time to
   each converted pane and SIM_TIME to Isaac, a simulated-clock stack is always cold-started, the mission wrapper
   hands the driver --sim-time, and READY verifies the clock before it certifies a stack.
"""
import ast
import importlib.util
import os
import re
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, ROOT)
from controller_path import controller_dir      # noqa: E402

PKG = os.path.join(controller_dir(), "px4_vtol_direct_actuator")
LOGIC = os.path.join(ROOT, "extensions", "pegasus.simulator", "pegasus", "simulator", "logic")
bad = []


def check(ok, msg):
    print(("  ok    " if ok else "  FAIL  ") + msg)
    if not ok:
        bad.append(msg)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeNode:
    """use_sim_time and a ROS clock the test sets by hand."""

    def __init__(self, sim, t=0.0):
        self.sim, self.t = sim, t

    def get_parameter(self, name):
        assert name == "use_sim_time", name
        return SimpleNamespace(value=self.sim)

    def get_clock(self):
        node = self
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(round(node.t * 1e9))))


def main():
    lc = load(os.path.join(PKG, "loop_clock.py"), "loop_clock")

    print("1. LoopClock")
    for label, clk in (("no node", lc.LoopClock()), ("use_sim_time false", lc.LoopClock(FakeNode(False, 123.0)))):
        a = time.monotonic(); m = clk.monotonic(); b = time.monotonic()
        check(not clk.sim and a <= m <= b, f"{label}: monotonic() is time.monotonic()")
        a = time.perf_counter(); m = clk.perf_counter(); b = time.perf_counter()
        check(a <= m <= b, f"{label}: perf_counter() is time.perf_counter()")
        check(clk.period("k", 0.02) == 0.02 and clk.period("k", 0.02) == 0.02, f"{label}: period() is the nominal period, every call")
        check(clk.sample(55.5, 7.25) == 7.25, f"{label}: sample() is the caller's wall reading, the stamp ignored")
        t0 = time.perf_counter(); clk.sleep_until(t0 + 0.05); dt = time.perf_counter() - t0
        check(0.045 <= dt < 0.5, f"{label}: sleep_until() sleeps on perf_counter ({1e3 * dt:.0f} ms for 50)")
    node = FakeNode(True, 100.0)
    clk = lc.LoopClock(node)
    check(clk.sim and clk.monotonic() == 100.0 and clk.perf_counter() == 100.0, "use_sim_time: monotonic()/perf_counter() read the node's ROS clock")
    check(clk.period("slow", 0.02) == 0.02, "use_sim_time: a callback's first dt is the nominal period")
    node.t = 100.024
    check(abs(clk.period("slow", 0.02) - 0.024) < 1e-9, "use_sim_time: then the clock's delta (a 50 Hz timer fired on the 6th 4 ms step: 24 ms)")
    check(clk.period("slow", 0.02) == 0.02, "use_sim_time: a clock that has not moved returns nominal, never 0")
    check(clk.sample(55.5, 7.25) == 55.5 and clk.sample(0.0, 7.25) == 7.25 and clk.sample(None, 7.25) == 7.25,
          "use_sim_time: sample() is the sample's own stamp (an unstamped sample falls back)")
    node.t = 200.0
    stop = []

    def advance():
        while not stop:
            node.t += 0.004; time.sleep(0.002)
    th = threading.Thread(target=advance, daemon=True); th.start()
    w0 = time.perf_counter(); clk.sleep_until(200.1); w = time.perf_counter() - w0
    stop.append(1); th.join(1.0)
    check(node.t >= 200.1 - 1e-6 and w > 0.03, f"use_sim_time: sleep_until() waits for the CLOCK (0.1 s of it took {1e3 * w:.0f} ms of wall)")

    print("2. sim_clock (the simulator side)")
    code = ("import importlib.util, sys, time; s = importlib.util.spec_from_file_location('sc', sys.argv[1]); "
            "m = importlib.util.module_from_spec(s); s.loader.exec_module(m); m.advance(12345678); "
            "a = time.monotonic(); v = m.now(); b = time.monotonic(); "
            "print(m.ENABLED, m.time_us(), v if m.ENABLED else (a <= v <= b))")
    path = os.path.join(LOGIC, "sim_clock.py")
    env0 = {k: v for k, v in os.environ.items() if k != "SIM_TIME"}
    out0 = subprocess.run([sys.executable, "-c", code, path], env=env0, capture_output=True, text=True).stdout.split()
    out1 = subprocess.run([sys.executable, "-c", code, path], env=dict(env0, SIM_TIME="1"), capture_output=True, text=True).stdout.split()
    check(out0 == ["False", "12345678", "True"], f"unset: now() is time.monotonic() ({out0})")
    check(out1 == ["True", "12345678", "12.345678"], f"SIM_TIME=1: now() is the PX4 backend's time in seconds ({out1})")

    print("3. no wall-clock duration left in the converted loop code")
    wall = re.compile(r"\btime\.(monotonic|perf_counter|time)\(\)")
    allowed = {
        os.path.join(PKG, "nmpc_cascade_node.py"): [
            "t_in = time.perf_counter()",                                   # the tick's compute time (and its hardware dt)
            "self._ims.append(time.perf_counter() - t_in)",                 # ims=, compute profiling
            "t0 = time.perf_counter()",                                     # the offline gate's synchronous solve timing
            "solve_ms = (time.perf_counter() - t0) * 1000.0"],              # ... printed only
        os.path.join(PKG, "nmpc_cascade_imu_node.py"): [],
        os.path.join(PKG, "geometric_hover_node.py"): [],
        os.path.join(PKG, "smc_outer_node.py"): [],
        os.path.join(PKG, "nmpc_cascade_steso_node.py"): [],
        os.path.join(PKG, "nmpc_cascade_indi_node.py"): [],
        os.path.join(PKG, "nmpc_cascade_tank_node.py"): [],
        os.path.join(PKG, "mocap_to_px4_ev.py"): [],
        os.path.join(LOGIC, "backends", "vtol_mavlink_backend.py"): [],  # (its HIL debug log uses _time.time())
        os.path.join(LOGIC, "backends", "px4_mavlink_backend.py"): [
            "if (time.time() - self._last_heartbeat_sent_time) > 1.0 or self._received_first_hearbeat == False:",
            "self._last_heartbeat_sent_time = time.time()",               # the 1 Hz MAVLink heartbeat: link keepalive
            "now = time.time()"],                                         # a debug-log throttle
        os.path.join(ROOT, "scripts", "fly_transition.py"): [
            "return time.time()", "t_wall = time.time()", "if time.time() - t_wall > 60.0:"],
        os.path.join(ROOT, "scripts", "fly_mission.py"): [
            "return time.time()", "t_wall = time.time()", "if time.time() - t_wall > 60.0:"],
        os.path.join(ROOT, "scripts", "fly_fsc_cpp.py"): [
            "return time.monotonic()", "t_wall = time.monotonic()", "if time.monotonic() - t_wall > 60.0:"],
    }
    for path, ok_lines in allowed.items():
        found = [ln.strip() for ln in open(path) if wall.search(ln.split("#")[0])]
        extra = [ln for ln in found if ln not in ok_lines]
        check(not extra and len(found) == len(ok_lines),
              f"{os.path.relpath(path, ROOT) if path.startswith(ROOT) else os.path.basename(path)}: "
              f"{len(found)} wall read(s), all accounted for" + (f" -- UNEXPECTED: {extra[:3]}" if extra else "")
              + (f" -- MISSING: {sorted(set(ok_lines) - set(found))}" if len(found) != len(ok_lines) and not extra else ""))
    for path in (os.path.join(PKG, "nmpc_cascade_node.py"), os.path.join(PKG, "geometric_hover_node.py"),
                 os.path.join(PKG, "smc_outer_node.py")):
        src = open(path).read()
        check("1.0 / self.gp(\"rate_hz\"), time" not in src and src.count("loop_clock.period(") == 1,
              f"{os.path.basename(path)}: its periodic dt comes from loop_clock.period() (once per tick)")

    print("4. the switch reaches every process")
    apc = open(os.path.join(os.path.dirname(controller_dir()), "fsc_autopilot_ros2_node", "single_vehicle_baseline", "client_lib", "src",
                            "single_vehicle_baseline_client.cpp")).read()
    check(apc.count("create_wall_timer") == 1 and "makeLoopTimer(outer_period_" in apc and "makeLoopTimer(inner_period_" in apc
          and "rclcpp::create_timer(this, this->get_clock()" in apc,
          "C++ autopilot: both loops through makeLoopTimer (wall timer, or the node clock under use_sim_time)")
    emu_dir = os.path.expanduser("~/ros2_ws/src/isaacsim_optitrack_ros2_emulator-master")
    emu = open(os.path.join(emu_dir, "src", "isaacsim_optitrack_ros2_emulator_node.cpp")).read()
    emul = open(os.path.join(emu_dir, "launch", "emulator_launch.py")).read()
    check(emu.count("create_wall_timer") == 1 and "rclcpp::create_timer(" in emu and "\"use_sim_time\"" in emu
          and "\"use_sim_time\": use_sim_time" in emul, "mocap emulator: its timer on the node clock under use_sim_time (a launch argument)")
    smc = open(os.path.join(ROOT, "scripts", "start_vtol_smc_hil.sh")).read()
    check(smc.count("--ros-args $SIMT") == 7, f"start_vtol_smc_hil.sh: use_sim_time on the 7 converted node panes ({smc.count('--ros-args $SIMT')})")
    check("SIM_TIME=$SIM_TIME SIM_THROTTLE_MS=${SIM_THROTTLE_MS:-}" in smc and "use_sim_time:=$SIMT_BOOL" in smc
          and "$EST_CMD" in smc and all("$BAG_SIMT" in ln for ln in smc.splitlines() if ln.strip().startswith("ros2 bag record"))
          and 'tmux set-environment -t "$SESSION" SIM_TIME' in smc,
          "start_vtol_smc_hil.sh: Isaac, the emulator, the estimator and the recorder get it; the session records it")
    fsc = open(os.path.join(ROOT, "scripts", "start_vtol_fsc_hil.sh")).read()
    check("SIM_TIME=$SIM_TIME" in fsc and "use_sim_time:=$SIMT_BOOL" in fsc and '--params-file \\"$AUTOPILOT_PARAMS\\" $SIMT' in fsc
          and "$BAG_SIMT" in fsc, "start_vtol_fsc_hil.sh: Isaac, the emulator, the autopilot and the recorder get it")
    rh = open(os.path.join(ROOT, "scripts", "restart_hil.sh")).read()
    check('[ "${SIM_TIME:-0}" = 1 ] || [ "${_SESS_ST:-0}" != "${SIM_TIME:-0}" ]' in rh,
          "restart_hil.sh: a simulated-clock stack, or a stack on the other clock, is torn down and cold-started")
    fm = open(os.path.join(ROOT, "scripts", "fly_slosh_mission.sh")).read()
    check('SIMT_ARG="--sim-time"' in fm and '"$ROOT/scripts/fly_transition.py" $SIMT_ARG' in fm and "dwell 25" in fm,
          "fly_slosh_mission.sh: the driver gets --sim-time on a simtime=1 stack; the EKF settle is a dwell on its clock")
    sh = open(os.path.join(ROOT, "scripts", "start_slosh_hil.sh")).read()
    check('grep -q "clock=sim"' in sh and "simulated clock" in sh and "/clock is not advancing" in sh
          and sh.count("ros2 topic hz $HZ_SIM") == 4 and "refused with HW=1" in sh,
          "start_slosh_hil.sh: READY verifies the clock in every process, measures rates on it, refuses it with HW=1")

    print("5. the ground station (gs_clock, GS_SIM_TIME=1)")
    gs_src = os.path.expanduser("~/ros2_ws/src/ros2_ground_station_gui/src")
    code = ("import importlib.util, os, sys, time, types; "
            "s = importlib.util.spec_from_file_location('gs_clock', os.path.join(sys.argv[1], 'ROS_Node', 'gs_clock.py')); "
            "g = importlib.util.module_from_spec(s); s.loader.exec_module(g); "
            "n = types.SimpleNamespace(t=50.0); "
            "n.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=int(n.t * 1e9))); "
            "g.attach(n); a = time.time(); v = g.now(); b = time.time(); "
            "r = [g.ENABLED, (a <= v <= b) if not g.ENABLED else v, g.tick('k', 0.5)]; n.t = 50.2; r.append(g.tick('k', 0.5)); "
            "r.append(g.tick('k', 0.5)); g.reset('k'); n.t = 99.0; r.append(g.tick('k', 0.5)); print(r)")
    env0 = {k: v for k, v in os.environ.items() if k not in ("GS_SIM_TIME", "SIM_TIME")}
    o0 = subprocess.run([sys.executable, "-c", code, gs_src], env=env0, capture_output=True, text=True)
    o1 = subprocess.run([sys.executable, "-c", code, gs_src], env=dict(env0, GS_SIM_TIME="1"), capture_output=True, text=True)
    check(o0.stdout.strip() == "[False, True, 0.5, 0.5, 0.5, 0.5]",
          f"unset: now() is time.time(), every tick is its nominal interval ({o0.stdout.strip() or o0.stderr[-200:]})")
    r1 = o1.stdout.strip()
    check(r1.startswith("[True, 50.0, 0.5, 0.2") and r1.endswith(", 0.0, 0.5]"),
          f"GS_SIM_TIME=1: now() is the node's clock, a tick is the clock's delta, 0 when it stands still, nominal after reset ({r1 or o1.stderr[-200:]})")
    tp = open(os.path.join(gs_src, "ROS_Node", "trajectory_player.py")).read()
    rn = open(os.path.join(gs_src, "ROS_Node", "ros_single_drone_control.py")).read()
    check("return gs_clock.now()" in tp and "_land_ticks" not in tp and "_bt_ticks" not in tp
          and "dt = tick_dt * self.spin_tscale.value()" in tp and "self._tick_mission(tick_dt)" in tp
          and tp.count("gs_clock.now() - self._hover_pending_t") == 1 and "_time.time()" not in tp,
          "trajectory tab: mission phases, playback, fly-to-point legs, both polls and the staged STOP on gs_clock")
    check("parameter_overrides=[Parameter('use_sim_time', value=True)] if gs_clock.ENABLED else []" in rn and "gs_clock.attach(self)" in rn,
          "the GUI's node runs on /clock under GS_SIM_TIME=1 and is the clock gs_clock reads")
    check("GS_SIM_TIME=$SIM_TIME" in smc and "GS_SIM_TIME=$SIM_TIME" in fsc and "GS_SIM_TIME=1" in sh,
          "both launchers hand the switch to the ground station; READY checks the running GS's environment")

    print("6. the simulator's Phase 4 knobs (render rate, real-time pacing, profiling, frame log) are off unless set")
    scene_src = open(os.path.join(ROOT, "application", "vtol", "03_vtol_px4_hil.py")).read()
    tree = ast.parse(scene_src)
    fns = {n.name: ast.get_source_segment(scene_src, n) for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    check('_rhz = float(os.environ.get("SIM_RENDER_HZ", "0") or 0.0)' in scene_src and "if _rhz > 0.0:" in scene_src
          and "self.pg._world = World(**_ws)" in scene_src and "physics_dt" not in scene_src.split("_ws = dict(")[1].split("World(**_ws)")[0],
          "SIM_RENDER_HZ: only rendering_dt moves, only when set (the physics step is never touched)")
    check('realtime = os.environ.get("SIM_REALTIME", "") == "1"' in fns["run"]
          and 'prof_s = float(os.environ.get("SIM_STEP_PROFILE", "0") or 0.0)' in fns["run"]
          and 'flog_path = os.environ.get("SIM_FRAME_LOG", "").strip()' in fns["run"],
          "SIM_REALTIME / SIM_STEP_PROFILE / SIM_FRAME_LOG: each defaults to off")
    run_tree = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "run")
    step_if = [n for n in ast.walk(run_tree) if isinstance(n, ast.If) and ast.unparse(n.test) == "step_pace"]
    check('step_pace = os.environ.get("SIM_REALTIME", "") == "step"' in fns["run"] and len(step_if) == 1
          and "realtime_step" in ast.unparse(step_if[0]) and fns["run"].count('"realtime_step"') == 1,
          "SIM_REALTIME=step: the per-physics-step pacer is registered only when asked for")
    check("simulation_app.close()" in fns["run"] and "simulation_app.close()" not in fns["_dump_profile"]
          and "timeline.stop()" not in fns["_dump_profile"],
          "the app closes when run() ends, never when a profile is written (a profile once ended the flight)")
    rb = open(os.path.join(ROOT, "extensions", "pegasus.simulator", "pegasus", "simulator", "logic", "backends",
                           "ros2_backend.py")).read()
    check('self._spin_every = 1 if self._sub_control else max(1, int(os.environ.get("SIM_ROS_SPIN_EVERY", "1") or 1))' in rb
          and rb.count("rclpy.spin_once(self.node, timeout_sec=0)") == 1,
          "SIM_ROS_SPIN_EVERY: every step unless set, and never for a backend that takes commands")
    check("PEGASUS_CHASE_CAM=${PEGASUS_CHASE_CAM:-1}" in smc and "PEGASUS_CHASE_CAM=${PEGASUS_CHASE_CAM:-1}" in fsc,
          "the chase camera's switch reaches the Isaac pane ON by default (the scene reads an empty value as off)")
    check(all(f'_p4_refuse "{k}' in sh for k in ("SIM_RENDER_HZ=", "SIM_REALTIME=1", "SIM_REALTIME=step",
                                                 "SIM_ROS_SPIN_EVERY=", "PEGASUS_CHASE_CAM=0"))
          and "cut -c1-400" in sh.split("CLOCK_LINE=")[1].split("\n")[0],
          "READY refuses unless Isaac's clock line reports every Phase 4 knob that was asked for")
    check('BAG_QOS=""' in smc and 'if [ "${BAG_BEST_EFFORT:-0}" = 1 ]; then' in smc and smc.count("$BAG_QOS -o") == 2,
          "BAG_BEST_EFFORT: the recorder's QoS override only when asked for, on both recorder lines")
    fwd = ("SIM_RENDER_HZ=", "SIM_REALTIME=", "SIM_STEP_PROFILE=", "SIM_FRAME_LOG=", "SIM_ROS_SPIN_EVERY=")
    check(all(k in smc and k in fsc and k in rh for k in fwd),
          "the three launchers forward every Phase 4 knob inline to the Isaac pane")

    print("7. no short-lived DDS participants while the loop flies (simtime=1)")
    fm = open(os.path.join(ROOT, "scripts", "fly_slosh_mission.sh")).read()
    blk = fm.split('if [ "$STACK_ST" = 1 ]; then\n  WATCH_FILE=')[1].split("\nfi\n")[0] if 'WATCH_FILE=' in fm else ""
    sup = fm.split("while kill -0 \"$FPID\"")[1].split("\ndone\n")[0]
    check("loop_watch.py" in blk and "trap 'kill \"$WPID\"" in blk and "clock_s(){ if watch_ok" in blk
          and 'if [ -n "$WATCH_FILE" ] && watch_ok; then' in sup,
          "fly_slosh_mission.sh: one long-lived watcher answers the dwell's clock and the supervisor's mocap reads")
    lw = open(os.path.join(ROOT, "scripts", "loop_watch.py")).read()
    check(lw.count("qos_profile_sensor_data)") == 2 and "create_publisher" not in lw,
          "loop_watch.py: best-effort reader only -- nothing on the loop can wait for it")
    ft = open(os.path.join(ROOT, "scripts", "fly_transition.py")).read()
    pset_src = ft.split("def pset(")[1].split("\n_PSET_CLIENTS")[0]
    check("if SIM_TIME and _CLOCK_NODE is not None:" in pset_src and "except Exception as e:" in pset_src
          and "import yaml" not in ft,
          "fly_transition.py: --sim-time sets parameters in-process, falls back to the CLI on any error, needs no yaml")

    print("FAIL" if bad else "ALL PASS", len(bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
