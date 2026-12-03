#!/usr/bin/env python3
"""The transition schedule every cascade flies is generated INSIDE the controller repository, and is
bit-identical to the AVTOL generator it was taken from.

    ~/envs/isaac_env/bin/python3 tests/test_transition_schedule.py

WHY THIS IS PINNED (2026-12-02). Until then nmpc6.Schedule -> lib/fsc_transition_ref.py imported
`transition_reference_consistent.TransitionRefInterp` (and its `config.py`) at run time from
~/Documents/.../AVTOL_Work-main/Aircraft_Model_SO3_pathfollowing -- a folder in no repository of
this build, with a silent fall-back to the older `transition_reference.py` on any import error. A
fresh machine could not start a cascade, and an edit in that folder changed what every cascade flew
without a commit anywhere. The generator now lives in lib/transition_schedule.py, reduced to what the
controllers use. Its arithmetic was kept in the original's operation order, so the schedule did not
move: the flown gate lines still hash steso 03d9a349..., IMU 4a557a30... with the AVTOL folder
blocked from import.

  1. self-contained: building every user of the schedule (FSCTransitionProfile, nmpc6.Schedule, the
     mission profile) in a fresh process loads NOTHING from the AVTOL folder and no `config` module;
  2. parity: when the AVTOL original is on this machine (AVTOL_REF_DIR, else the default path), the
     in-repo generator reproduces it BITWISE -- the flown parameter sets plus a climb with a heading
     change (the gamma / psi path) and a forced cruise thrust (the T_cruise path) -- and the coupled
     thrust/tilt solver does on 20000 random inputs. Skipped, and said so, when the original is absent;
  3. the profile's own trim checks (lib/fsc_transition_ref.py's selftest) pass;
  4. the generator has no physical defaults (the original defaulted them to the 1325 kg AVTOL).
"""
import importlib.util
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from controller_path import controller_dir              # noqa: E402

CTRL = controller_dir()
sys.path.insert(0, CTRL)
from px4_vtol_direct_actuator.lib import fsc_transition_ref as ftr       # noqa: E402
from px4_vtol_direct_actuator.lib import transition_schedule as ts       # noqa: E402

AVTOL_DIR = os.environ.get("AVTOL_REF_DIR") or os.path.expanduser(
    "~/Documents/PhDStudies/ControlDesign_VTOL/NMPC_Design/AVTOL_Work-main/"
    "Aircraft_Model_SO3_pathfollowing")
ARRAYS = ("t_arr", "Vref_arr", "beta_arr", "alpha_arr", "Ttot_arr", "de_trim_arr",
          "gamma_arr", "z_arr", "psi_arr")
NOTES = []

_PROBE = r"""
import importlib.machinery, sys
class _Refuse:
    def find_spec(self, name, path=None, target=None):
        spec = importlib.machinery.PathFinder.find_spec(name, path)
        if spec is not None and spec.origin and "AVTOL_Work" in spec.origin:
            raise ImportError("blocked import of %s from %s" % (name, spec.origin))
        return None
sys.meta_path.insert(0, _Refuse())
sys.path.insert(0, sys.argv[1])
from px4_vtol_direct_actuator.lib import fsc_transition_ref as f, fsc_mission_ref as fm
from px4_vtol_direct_actuator.lib import transition_schedule as t
from px4_vtol_direct_actuator import nmpc6_cruise_node as n6
f.FSCTransitionProfile(V_cruise=15.0, tf=20.0)
n6.Schedule(V_cruise=16.0, tilt_cap_deg=90.0, alpha_max_deg=8.0).at(9.0)
fm.FSCMissionProfile(target=(150.0, 0.0), V_cruise=14.0, tilt_cap_deg=90.0)
bad = sorted(m for m, mod in sys.modules.items() if "AVTOL_Work" in (getattr(mod, "__file__", None) or ""))
print("LOADED_FROM_AVTOL", bad)
print("CONFIG_MODULE", "config" in sys.modules)
print("GENERATOR", t.__file__)
"""


def test_self_contained():
    r = subprocess.run([sys.executable, "-c", _PROBE, CTRL], capture_output=True, text=True,
                       timeout=600)
    assert r.returncode == 0, f"probe failed:\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}"
    out = dict(ln.split(" ", 1) for ln in r.stdout.splitlines() if ln.split(" ", 1)[0] in
               ("LOADED_FROM_AVTOL", "CONFIG_MODULE", "GENERATOR"))
    assert out.get("LOADED_FROM_AVTOL") == "[]", f"modules loaded from AVTOL: {out.get('LOADED_FROM_AVTOL')}"
    assert out.get("CONFIG_MODULE") == "False", "a module named `config` was imported"
    gen = os.path.realpath(out.get("GENERATOR", ""))
    assert gen.startswith(os.path.realpath(CTRL) + os.sep), f"generator outside the repo: {gen}"


def _load_original():
    path = os.path.join(AVTOL_DIR, "transition_reference_consistent.py")
    if not (os.path.isfile(path) and os.path.isfile(os.path.join(AVTOL_DIR, "config.py"))):
        return None
    sys.path.insert(0, AVTOL_DIR)
    try:
        spec = importlib.util.spec_from_file_location("avtol_transition_reference_consistent", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.path.remove(AVTOL_DIR)
    return mod


def _fsc_kwargs(**over):
    p = dict(ftr.FSC)
    kw = dict(tf=20.0, dt=0.02, beta_hover_deg=90.0, beta_cruise_deg=0.0, V_start=0.0, V_cruise=15.0,
              z_start=0.0, z_final=0.0, heading_change_deg=0.0,
              m=p["m"], g=p["g"], rho=p["rho"], S=p["S"], CL0=p["CL0"], CL_alpha=p["CL_alpha"],
              CD0=p["CD0"], k_induced=p["k_induced"], Cm0=p["Cm0"], Cm_alpha=p["Cm_alpha"],
              Cm_de=p["Cm_de"], T_max_total=p["T_max_total"], alpha_max_deg=p["alpha_max_deg"],
              a_margin=p["a_margin"], accel_cap=p["accel_cap"],
              cruise_thrust_margin=p["cruise_thrust_margin"])
    kw.update(over)
    return kw


def test_parity_with_the_avtol_original():
    orig = _load_original()
    if orig is None:
        NOTES.append(f"parity SKIPPED: the AVTOL original is not on this machine ({AVTOL_DIR})")
        return
    cases = {
        "flown Vc 15 (fsc_transition_ref default)": _fsc_kwargs(),
        "flown Vc 16 (the cascades)": _fsc_kwargs(V_cruise=16.0),
        "Vc 18": _fsc_kwargs(V_cruise=18.0),
        "dt 0.01, tf 25, Vc 14": _fsc_kwargs(dt=0.01, tf=25.0, V_cruise=14.0),
        "climb 0->5 m + 30 deg heading change": _fsc_kwargs(z_final=5.0, heading_change_deg=30.0),
        "forced cruise thrust (T_cruise)": _fsc_kwargs(T_cruise=3.0),
        "alpha_max 12, accel_cap 4, T_hover 30": _fsc_kwargs(alpha_max_deg=12.0, accel_cap=4.0,
                                                             T_hover=30.0),
    }
    for name, kw in cases.items():
        a = orig.TransitionRefInterp.from_params(**kw)
        b = ts.TransitionSchedule.from_params(**kw)
        for arr in ARRAYS:
            x = np.asarray(getattr(a, arr)); y = np.asarray(getattr(b, arr))
            assert x.shape == y.shape and x.tobytes() == y.tobytes(), \
                f"{name}: {arr} differs (max |d| {np.max(np.abs(x - y)) if x.shape == y.shape else 'shape'})"
    rng = np.random.default_rng(11)
    for _ in range(20000):
        args = (rng.uniform(-10, 60), rng.uniform(0, 15), rng.uniform(-3, 4), rng.uniform(5, 60),
                rng.uniform(0.5, 6), float(rng.choice([0.0, rng.uniform(1, 80)])),
                rng.uniform(0, 0.5), rng.uniform(1.0, math.pi / 2), rng.uniform(1.0, 1.3))
        ra = orig._solve_coupled_thrust_and_beta(*args)
        rb = ts.solve_coupled_thrust_and_beta(*args)
        assert np.array(ra).tobytes() == np.array(rb).tobytes(), f"coupled solver differs at {args}"
    NOTES.append(f"parity: {len(cases)} schedules x {len(ARRAYS)} arrays + 20000 solver calls "
                 f"bit-identical to {os.path.join(AVTOL_DIR, 'transition_reference_consistent.py')}")


def test_profile_physics():
    devnull = open(os.devnull, "w")
    old, sys.stdout = sys.stdout, devnull
    try:
        rc = ftr._selftest()
    finally:
        sys.stdout = old
        devnull.close()
    assert rc == 0, "lib/fsc_transition_ref.py selftest failed (run it directly for the table)"


def test_no_physical_defaults():
    try:
        ts.TransitionSchedule.from_params(tf=2.0, dt=0.1, V_cruise=10.0)
    except TypeError:
        return
    raise AssertionError("from_params ran without the aircraft's mass/aero (the 1325 kg default trap)")


if __name__ == "__main__":
    fails = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as e:
                fails += 1
                print(f"FAIL {name}: {e}")
    for n in NOTES:
        print("     " + n)
    print(f"generator: {ts.__file__}")
    sys.exit(1 if fails else 0)
