#!/usr/bin/env python
"""
VTOL under PX4 SITL HIL  (Step 4 of the VTOL bring-up).

This is the VTOL analogue of application/px4_base/01_px4_single_drone.py.  It
spawns the generic articulated VTOL and wires it to PX4 over the MAVLink HIL
link via PX4VTOLMavlinkBackend, which routes PX4's actuator outputs into the
VTOL's channels (motors + tilt servo + elevons).

PX4 SITL is launched SEPARATELY (a tmux script), running a VTOL airframe.  With
`direct_actuator` offboard (a ROS2 node streaming ActuatorMotors / ActuatorServos
— see docs/direct_actuator_offboard.md), PX4 passes commands straight through to
its outputs and the simulator applies them.

Bring-up tips:
  - Launch this with  PEGASUS_HIL_DEBUG=1  to log the actuator path:
      [VTOL_HIL vid=0] armed=True controls[:8]=[...] -> {'throttle_front_L': ..., 'tilt': ...}
    Use that to VERIFY / fix the channel_map (the actuator index order is
    airframe-dependent).
  - The connection waits for PX4 SITL on TCP 4560+vehicle_id.
"""

import os
import time

import carb
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import omni.timeline
from omni.isaac.core.world import World
import omni.usd
from isaacsim.core.utils.prims import is_prim_path_valid

from pegasus.simulator.params import SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from fsc_aerial_manipulation.rotorcraft import (
    spawn_vtol_with_mavlink,
    fsc_cad_vtol_config,
    fsc_cad_vtol_slosh_config,
)
from fsc_aerial_manipulation.rotorcraft.vtol_utils import (
    load_airframe, airframe_vtol_config, airframe_vtol_slosh_config,
)
from fsc_aerial_manipulation.utils import add_dome_lighting
from pegasus.simulator.logic.dynamics.slosh import TankConfig, default_tank, describe as describe_tank

# PX4 SITL airframe for the CAD quad (2 front tilting + 2 rear static rotors).
# px4_vehicle_model is informational here (px4_autolaunch=False — the tmux script
# starts SITL with this airframe); the channel_map is auto-selected to match.
PX4_VTOL_AIRFRAME = "fsc_quad_tiltrotor"


class VTOLPx4HilApp:
    def __init__(self):
        self.timeline = omni.timeline.get_timeline_interface()

        stage = omni.usd.get_context().get_stage()
        add_dome_lighting(
            stage=stage, dome_path="/World/DomeLight",
            intensity=2500.0, exposure=0.0, color=(1.0, 1.0, 1.0),
        )

        self.pg = PegasusInterface()
        # ★ SIM_RENDER_HZ (Phase 4, 2026-11-02; unset = Pegasus's 60 Hz): the GUI render rate. The physics step
        # (1/250 s) and so the dynamics are untouched -- each rendered frame simply carries more physics steps.
        # The render was 56% of the wall time on an idle machine (every 4th physics step paid ~12 ms for it).
        _ws = dict(self.pg._world_settings)
        _rhz = float(os.environ.get("SIM_RENDER_HZ", "0") or 0.0)
        if _rhz > 0.0:
            _ws["rendering_dt"] = 1.0 / _rhz
        self.pg._world_settings = _ws
        self.pg._world = World(**_ws)
        self.world = self.pg.world

        # Large open flat terrain (no walls) + scaled up, so the VTOL can fly a long
        # transition (accelerate to cruise, tilt to 90 deg, fly far) and land far out.
        # load_environment() is ASYNC -> pump updates until the layout prim exists, scale it.
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Flat Plane"])
        try:
            from pxr import UsdGeom, Gf
            _stage = omni.usd.get_context().get_stage()
            _scaled = False
            for _ in range(400):
                simulation_app.update()
                _layout = _stage.GetPrimAtPath("/World/layout")
                if _layout and _layout.IsValid():
                    UsdGeom.XformCommonAPI(_layout).SetScale(Gf.Vec3f(8.0, 8.0, 1.0))
                    carb.log_warn("Expanded ground (/World/layout x8) for long-range flight")
                    _scaled = True
                    break
            if not _scaled:
                carb.log_warn("layout prim never appeared; ground left at default size")
        except Exception as _e:
            carb.log_warn(f"could not scale ground: {_e}")
        simulation_app.update()

        # Spawn the dual INDEPENDENT-tiltrotor wired to PX4 HIL.
        #   - config       : the dual tiltrotor airframe (2 tilt rotors + a/e/r)
        #   - channel_map  : how PX4's actuator outputs map to this airframe's
        #                    channels (motor_left/right, tilt_left/right,
        #                    aileron/elevator/rudder) — VERIFY w/ PEGASUS_HIL_DEBUG=1
        # VTOL_ROS2_STATE=1 also publishes /uav_0/state/{pose,twist,twist_inertial}
        # (feeds the mocap emulator + controller). Off by default -> plain HIL.
        publish_state = os.environ.get("VTOL_ROS2_STATE", "0") not in ("0", "", "false", "False")
        if publish_state:
            carb.log_warn("VTOL_ROS2_STATE set -> publishing /uav_0/state/* for mocap")

        # VTOL_SLOSH=1 flies the SAME airframe on the free-surface-tank model
        # (VTOLSlosh) instead of the baseline VTOL.
        #   VTOL_TANK=1 (default when VTOL_SLOSH is on) mounts the tank: phase 2
        #     of the tank plan, the liquid carried as DEAD MASS at the assembled
        #     CG -- +0.502 kg, CG unmoved, stall 14.13 -> 15.12 m/s.
        #   VTOL_TANK=0 gives the phase-1 configuration: the copy with NO tank,
        #     step-for-step identical to the baseline. That is the control case,
        #     and it is how the copy itself was verified before any mass was added.
        #   VTOL_TANK=slosh mounts the tank WITH the free surface (phase 3): the
        #     same dead mass plus the pendulum analogue pushing on the airframe.
        # The control model must carry the same mass (so3.M); the simulator's
        # tests/test_tank_model_pairing.py fails if the two ever drift apart.
        use_slosh = os.environ.get("VTOL_SLOSH", "0") not in ("0", "", "false", "False")
        tank_mode = os.environ.get("VTOL_TANK", "1").strip().lower()
        use_tank = tank_mode not in ("0", "", "none", "false")
        # VTOL_CG_DX: move the AIRFRAME's CG this far forward without telling the
        # controller -- the L1 augmentation's test bed. This is the mismatch that has
        # actually happened here (the assembled CG was wrong by 2 cm twice in this
        # project's history) and the one hardware will have. Rotors stay where they
        # are in the body, so the thrust arms change: 38.8 N x 3 cm = 1.2 N.m of
        # standing pitch moment the trim does not know about. (A 3 cm TANK offset,
        # by contrast, moves the assembled CG by 3.8 mm and is not a driver.)
        cg_dx = float(os.environ.get("VTOL_CG_DX", "0") or 0.0)
        # ★ WHICH AIRFRAME (2026-10-27). FSC_AIRFRAME_ID names the controllers' airframe file; when that
        # file carries a [layout] section it is a complete airframe and the PLANT is built from it too
        # (vtol_utils.airframe_vtol_config) -- the build plan's aircraft, which has no CAD. Without one
        # (the default airframe_id.cfg) the plant is the CAD quad, as before. The banner's af= is the
        # file's digest; the launcher holds it to the controllers' banners.
        af_path = os.environ.get("FSC_AIRFRAME_ID") or None
        _af = load_airframe(af_path)
        from_file = bool(getattr(_af, "has_layout", False))
        carb.log_warn(f"[VTOL] airframe: {_af.path} af={_af.digest()} "
                      + ("plant BUILT FROM THE FILE" if from_file else "plant = the CAD quad"))
        if use_slosh:
            # VTOL_TANK_KG selects the water mass (0.1 / 0.502 / 0.7 flown); the controllers read
            # the SAME variable, so a value forwarded to this pane and not to theirs is a
            # plant/model mismatch -- the launcher checks both banners against it.
            tank = default_tank(slosh=(tank_mode == "slosh")) if use_tank else None
            # VTOL_TANK_DX: mount the tank this far FORWARD of the CG without telling the
            # controller -- the L1 augmentation's test bed. 0 = at the CG.
            tank_dx = float(os.environ.get("VTOL_TANK_DX", "0") or 0.0)
            if from_file:
                tank_dz = float(os.environ.get("VTOL_TANK_DZ", "0") or 0.0)
                vtol_config, _ = airframe_vtol_slosh_config(af_path, tank=tank, tank_dx=tank_dx, tank_dz=tank_dz)
            else:
                vtol_config = fsc_cad_vtol_slosh_config(tank=tank, tank_dx=tank_dx)
            if cg_dx != 0.0:
                from dataclasses import replace as _replace
                c = vtol_config.body_com_offset
                vtol_config = _replace(vtol_config, body_com_offset=(c[0] + cg_dx, c[1], c[2]))
                carb.log_warn(f"VTOL_CG_DX={cg_dx:+.3f} m -> airframe CG moved forward "
                              f"(the controller is not told)")
            if use_tank and tank_dx != 0.0:
                carb.log_warn(f"VTOL_TANK_DX={tank_dx:+.3f} m -> tank mounted OFF the CG "
                              f"(the controller is not told)")
            carb.log_warn("VTOL_SLOSH set -> VTOLSlosh model, tank="
                          + ("None (phase 1)" if not use_tank else
                             "MOUNTED + SLOSH (phase 3, pendulum)" if tank.slosh else
                             "MOUNTED (phase 2, dead mass)")
                          + (f"  water={tank.fluid_mass:.3f} kg  [{describe_tank(tank)}]" if use_tank else ""))
        else:
            vtol_config = airframe_vtol_config(af_path)[0] if from_file else fsc_cad_vtol_config()

        self.vtol_path = spawn_vtol_with_mavlink(
            px4_path=self.pg.px4_path,
            px4_vehicle_model=PX4_VTOL_AIRFRAME,
            vehicle_id=0,
            spawn_pos=(0.0, 0.0, 0.3),
            spawn_euler=(0.0, 0.0, 0.0),
            config=vtol_config,                  # CAD quad; channel_map auto-selected
            publish_state_ros2=publish_state,
        )
        simulation_app.update()

        if is_prim_path_valid(self.vtol_path):
            carb.log_warn(f"Spawned VTOL at {self.vtol_path}")
        else:
            carb.log_error(f"VTOL prim was not created at {self.vtol_path}")

        self.world.reset()
        self.pg.set_viewport_camera([5.0, -5.0, 3.0], [0.0, 0.0, 0.5])
        self.stop_sim = False

        # ★ THE LOOP'S CLOCK. SIM_TIME=1 (logic/sim_clock.py): the ROS 2 backend publishes /clock = the time PX4
        # runs on, and every loop process is launched with use_sim_time. SIM_THROTTLE_MS (a sim-only TEST knob)
        # sleeps that long in every physics step -- a deliberately slow simulator for the real-time-factor
        # invariance test; unset = no callback at all. The launcher reads this line to verify both.
        from pegasus.simulator.logic import sim_clock
        _thr = float(os.environ.get("SIM_THROTTLE_MS", "0") or 0.0)
        if _thr > 0.0:
            self.world.add_physics_callback("sim_throttle", lambda dt: time.sleep(_thr * 1e-3))
        carb.log_warn(f"[VTOL] clock: {'simulated (SIM_TIME=1): /clock = PX4 time' if sim_clock.ENABLED else 'wall'}"
                      + (f", throttle {_thr:.1f} ms per physics step" if _thr > 0.0 else "")
                      + f", physics {1.0 / _ws['physics_dt']:.0f} Hz, render {1.0 / _ws['rendering_dt']:.0f} Hz"
                      + (", real-time pacing ON" if os.environ.get("SIM_REALTIME", "") == "1" else "")
                      + (", real-time pacing ON per physics step" if os.environ.get("SIM_REALTIME", "") == "step" else "")
                      + (f", ROS state node spun every {os.environ['SIM_ROS_SPIN_EVERY']} steps"
                         if (os.environ.get("SIM_ROS_SPIN_EVERY", "") or "1") != "1" else "")
                      + (", chase camera OFF" if os.environ.get("PEGASUS_CHASE_CAM", "1") in ("0", "", "false", "False") else ""))
        # where the plant's attitude is read (vehicle.py ATTITUDE_SOURCE; PEGASUS_ATT_SOURCE=usd = the pre-2026-12-11 source)
        from pegasus.simulator.logic.vehicles.vehicle import ATTITUDE_SOURCE as _att_src
        carb.log_warn("[VTOL] attitude: " + ("physx (fresh every physics step)" if _att_src == "physx"
                                              else "usd (refreshed once per rendered frame; legacy)"))

    def run(self):
        self.timeline.play()
        carb.log_warn(
            "VTOLPx4HilApp render loop "
            f"(DISPLAY={os.environ.get('DISPLAY')}, running={simulation_app.is_running()})"
        )
        # ---- CHASE CAMERA: follow the VTOL body (keeps it centred as it flies far). --------
        # Toggle with PEGASUS_CHASE_CAM=0 (static camera). Offset (world ENU, m) behind/left/above
        # the vehicle via PEGASUS_CHASE_OFFSET="dx,dy,dz". Read the live pose from the vehicle state.
        chase = os.environ.get("PEGASUS_CHASE_CAM", "1") not in ("0", "", "false", "False")
        try:
            off = [float(x) for x in os.environ.get("PEGASUS_CHASE_OFFSET", "-8,-8,4").split(",")]
        except Exception:
            off = [-8.0, -8.0, 4.0]
        vehicle = None
        if chase:
            try:
                vehicle = self.pg.get_vehicle(self.vtol_path)
            except Exception:
                try:
                    vehicle = self.pg.get_all_vehicles()[0]
                except Exception:
                    vehicle = None
            carb.log_warn(f"chase cam {'ON' if vehicle else 'OFF (no vehicle handle)'} offset={off}")
        cam = [0.0, 0.0, 0.0]; nstep = 0
        # ★ SIM_REALTIME=1 (Phase 4): never let simulated time run ahead of the wall clock -- after each frame,
        # sleep until the wall has caught up with the physics. With SIM_TIME=1 the loop is correct at any speed;
        # this makes it run AT real time, so the compute and DDS delays (which stay wall time) are the hardware's
        # too. A frame that took longer than its simulated duration is never caught up by sprinting (that would be
        # a burst faster than real time): the pacer re-anchors and the simulation stays that much behind the wall.
        # Unset = unthrottled, as before.
        realtime = os.environ.get("SIM_REALTIME", "") == "1"
        rt_t0 = rt_s0 = None
        # SIM_REALTIME=step: pace every PHYSICS STEP instead of every rendered frame. The frame pacer above lets a
        # frame's physics steps run as one burst (at render 20 Hz: 48 ms of simulated time in ~35 ms of wall, then
        # the clock stands still through the render) -- every loop process on /clock then sees time run ~1.4x inside
        # each burst. This pacer holds each step's end to its real-time slot; after a render the following steps run
        # unthrottled until they have caught up, by at most SIM_REALTIME_CATCHUP_MS (default: one rendered frame).
        # Behind by more than that, it accepts the loss and re-anchors -- it never sprints further.
        step_pace = os.environ.get("SIM_REALTIME", "") == "step"
        pace = {"w0": None, "s0": 0.0, "s": 0.0, "sleep": 0.0, "behind": 0.0, "last": 0.0}
        if step_pace:
            catchup = float(os.environ.get("SIM_REALTIME_CATCHUP_MS", "") or 1e3 * self.pg._world_settings["rendering_dt"]) * 1e-3

            def _pace_step(dt):
                pace["s"] += dt
                now_w = time.perf_counter()
                if pace["w0"] is None:
                    pace["w0"], pace["s0"] = now_w, pace["s"]
                    return
                ahead = (pace["s"] - pace["s0"]) - (now_w - pace["w0"])
                if ahead > 0.0:
                    time.sleep(ahead)
                    pace["sleep"] += ahead
                    pace["last"] = ahead
                else:
                    pace["behind"] = max(pace["behind"], -ahead)
                    if -ahead > catchup:
                        pace["w0"], pace["s0"] = now_w, pace["s"]

            self.world.add_physics_callback("realtime_step", _pace_step)
        # ★ SIM_STEP_PROFILE=<s> (Phase 4): profile <s> wall seconds of the run, starting SIM_STEP_PROFILE_DELAY
        # (default 150) s after play -- cProfile on this thread, which is where Isaac runs every physics callback
        # (vehicle, sensors, PX4 and ROS 2 backends) -- plus each frame's wall time against its simulated length.
        # Written to SIM_STEP_PROFILE_OUT (default ~/flight_bags/sim_step_profile.txt). Unset = no profiler at all.
        prof_s = float(os.environ.get("SIM_STEP_PROFILE", "0") or 0.0)
        prof_delay = float(os.environ.get("SIM_STEP_PROFILE_DELAY", "150") or 150.0)
        prof, prof_t0, prof_frames, t_play = None, None, [], time.time()
        self._stalls, self._stall_calls, stall_hb = 0, 0, None
        if os.environ.get("SIM_STALL_LOG", "") == "1":
            self._install_stall_log()
            stall_hb = time.time()
        # ★ SIM_FRAME_LOG=<path> (Phase 4): one CSV row per frame for the whole run -- the wall time at the frame's
        # end, the simulated time, the frame's own work (the step, before any real-time sleep) in ms, and its physics
        # steps: how many, and the mean and worst wall time between consecutive physics callbacks INSIDE the frame
        # (one physics step each: PhysX + every vehicle/sensor/backend callback; the gap that also carries the render
        # is the frame's work minus those). Flushed every second so a killed stack keeps it. No profiler: this is the
        # acceptance measurement. Unset = nothing (no callback is registered).
        flog_path = os.environ.get("SIM_FRAME_LOG", "").strip()
        flog, flog_flush, step_t = None, 0.0, []
        if flog_path:
            flog = open(os.path.expanduser(flog_path), "w")
            flog.write("wall_s,sim_s,work_ms,steps,step_mean_ms,step_max_ms,pace_sleep_ms,pace_behind_ms\n")
            # and every physics step: the wall gap since the previous step's end (the first step of a frame also
            # carries the previous frame's render) and the per-step pacer's sleep inside it (0 unless SIM_REALTIME=step)
            slog = open(os.path.expanduser(flog_path) + ".steps.csv", "w")
            slog.write("gap_ms,sleep_ms,first_of_frame\n")
            step_prev = [None]

            def _log_step(dt):
                t = time.perf_counter()
                if step_prev[0] is not None:
                    slog.write(f"{1e3 * (t - step_prev[0]):.3f},{1e3 * pace['last']:.3f},{int(not step_t)}\n")
                step_prev[0] = t
                pace["last"] = 0.0
                step_t.append(t)

            self.world.add_physics_callback("frame_log_step", _log_step)
        while not self.stop_sim:
            if not simulation_app.is_running():
                time.sleep(1.0)
                continue
            if prof_s > 0.0 and prof is None and prof_t0 is None and time.time() - t_play >= prof_delay:
                import cProfile
                prof = cProfile.Profile(); prof_t0 = time.time(); prof.enable()
            if prof is not None or flog is not None:
                f_w0, f_s0 = time.perf_counter(), self.world.current_time
            self.world.step(render=True)
            if flog is not None:
                f_w1 = time.perf_counter()
                gaps = [step_t[k] - step_t[k - 1] for k in range(1, len(step_t))]
                flog.write(f"{f_w1:.6f},{self.world.current_time:.6f},{1e3 * (f_w1 - f_w0):.3f},{len(step_t)},"
                           f"{1e3 * sum(gaps) / len(gaps) if gaps else 0.0:.3f},{1e3 * max(gaps) if gaps else 0.0:.3f},"
                           f"{1e3 * pace['sleep']:.3f},{1e3 * pace['behind']:.3f}\n")
                step_t.clear()
                pace["sleep"] = pace["behind"] = 0.0
                if f_w1 - flog_flush >= 1.0:
                    flog.flush(); slog.flush(); flog_flush = f_w1
            if prof is not None:
                prof_frames.append((time.perf_counter() - f_w0, self.world.current_time - f_s0))
                if time.time() - prof_t0 >= prof_s:
                    prof.disable()
                    self._dump_profile(prof, prof_frames)
                    prof = None
            if stall_hb is not None and time.time() - stall_hb >= 60.0:
                stall_hb = time.time()
                carb.log_warn(f"[VTOL] stall log: {self._stall_calls} calls timed, {self._stalls} over 50 ms so far")
            if realtime:
                now_w, now_s = time.perf_counter(), self.world.current_time
                if rt_t0 is None:
                    rt_t0, rt_s0 = now_w, now_s
                ahead = (now_s - rt_s0) - (now_w - rt_t0)
                if ahead > 0.0:
                    time.sleep(ahead)
                else:
                    rt_t0, rt_s0 = now_w, now_s      # late: accept it, never sprint to catch up
            if vehicle is not None:
                nstep += 1
                if nstep % 2 == 0:                     # every other frame -> smooth + cheap
                    try:
                        p = vehicle._state.position
                        eye = [float(p[0]) + off[0], float(p[1]) + off[1], float(p[2]) + off[2]]
                        # low-pass the camera eye so it glides rather than snapping (esp. at speed)
                        a = 0.15
                        cam = [cam[i] + a * (eye[i] - cam[i]) for i in range(3)] if nstep > 2 else eye
                        self.pg.set_viewport_camera(cam, [float(p[0]), float(p[1]), float(p[2])])
                    except Exception:
                        pass

        carb.log_warn("VTOLPx4HilApp closing.")
        if flog is not None:
            flog.close(); slog.close()
        self.timeline.stop()
        simulation_app.close()

    def _install_stall_log(self):
        """SIM_STALL_LOG=1 (diagnostic): time every backend call, sensor update and ROS 2 publish made inside a physics
        step and log each one that takes over 50 ms -- to name what holds a physics step for ~336 ms on a 3 s grid
        (found 2026-11-02 by SIM_FRAME_LOG). Unset = nothing is wrapped."""
        import functools
        try:
            veh = self.pg.get_vehicle(self.vtol_path)
        except Exception:
            veh = self.pg.get_all_vehicles()[0]

        def wrap(obj, name, label):
            f = getattr(obj, name, None)
            if f is None or not callable(f):
                return 0

            @functools.wraps(f)
            def timed(*a, **k):
                t = time.perf_counter()
                r = f(*a, **k)
                dt = time.perf_counter() - t
                if dt > 0.05:
                    self._stalls += 1
                    carb.log_warn(f"[VTOL] STALL {1e3 * dt:.0f} ms in {label}")
                return r
            setattr(obj, name, timed)
            return 1

        n = 0
        for b in veh._backends:
            bn = type(b).__name__
            for m in ("update", "update_state", "update_sensor", "update_graphical_sensor"):
                n += wrap(b, m, f"{bn}.{m}")
            for attr, v in list(vars(b).items()):
                if type(v).__name__ == "Publisher" and hasattr(v, "publish"):
                    n += wrap(v, "publish", f"{bn}.{attr}.publish")
        for sn in veh._sensors:
            n += wrap(sn, "update", f"sensor {type(sn).__name__}")
        self._stall_calls = n
        carb.log_warn(f"[VTOL] stall log ON: {n} calls timed")

    def _dump_profile(self, prof, frames):
        """SIM_STEP_PROFILE's report: the frames' wall time against their simulated length, then cProfile's top."""
        import io
        import pstats
        import numpy as np
        out = os.path.expanduser(os.environ.get("SIM_STEP_PROFILE_OUT", "~/flight_bags/sim_step_profile.txt"))
        w = np.array([f[0] for f in frames]); sdur = np.array([f[1] for f in frames])
        buf = io.StringIO()
        buf.write(f"frames {len(w)}  wall {w.sum():.2f} s  sim {sdur.sum():.2f} s  RTF {sdur.sum() / max(w.sum(), 1e-9):.3f}\n")
        buf.write(f"frame wall ms: mean {1e3 * w.mean():.2f} p50 {1e3 * np.median(w):.2f} p99 {1e3 * np.percentile(w, 99):.2f} "
                  f"worst {1e3 * w.max():.2f} | frame sim ms: mean {1e3 * sdur.mean():.2f} | frames over their sim length: "
                  f"{100 * np.mean(w > sdur + 1e-9):.1f}%\n\n")
        pstats.Stats(prof, stream=buf).sort_stats("cumulative").print_stats(45)
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w") as f:
            f.write(buf.getvalue())
        carb.log_warn(f"[VTOL] step profile -> {out}: " + buf.getvalue().splitlines()[0] + " | " + buf.getvalue().splitlines()[1])


def main():
    app = VTOLPx4HilApp()
    app.run()


if __name__ == "__main__":
    main()
