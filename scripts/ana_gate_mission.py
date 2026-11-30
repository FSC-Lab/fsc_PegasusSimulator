#!/usr/bin/env python3
"""Score an offline gate run of the HIL straight mission (2026-11-02), in the columns ana_rtf_invariance.py prints.

    python3 scripts/ana_gate_mission.py <gate stdout> [<gate stdout> ...] [--decel_at 50]

The gate line it expects (any cascade variant's node, the variant's own flags added):
    <node>.py --test --l1 --ttr 10 --lat 0.03 --comp 0.049 --slosh --outer_lag 0.03 --decel_at 50 --dur 75 --every 0.1
Phases as ana_rtf_invariance.py cuts them: transition = speed commanded until the rotors reach 88 deg, cruise =
until the decel, back-transition = from the decel; the stop is the first sample under 1 m/s after it. The
deceleration profile (time to 4 / 2 / 1 m/s) separates the controller's braking from a mission script's commands.
"""
import argparse
import re

import numpy as np

ROW = re.compile(r"\s+(\d+\.\d)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?\d+)\s+([+-][\d.]+)\s+([+-][\d.]+)\s+([+-][\d.]+)")


def score(path, tbt):
    rows, fails = [], "?"
    for ln in open(path):
        m = ROW.match(ln)
        mo = re.search(r"mot=\[([\d.,-]+)\]", ln)
        if m and mo:
            t, z, V, vc, tilt, _, th, _aoa, roll = map(float, m.groups())
            mot = [float(x) for x in mo.group(1).split(",")]
            el = float(re.search(r"elv=([+-][\d.]+)", ln).group(1))
            x = float(re.search(r"pos=\((-?\d+),", ln).group(1))
            rows.append((t, z, V, vc, tilt, th, roll, max(mot[:2]), max(mot[2:]), el, x))
        f = re.search(r"solve fails (\d+/\d+)", ln)
        if f:
            fails = f.group(1)
    a = np.array(rows)
    t, z, V, vc, tilt, th, roll, fr, rr, el, x = a.T
    ttr = t[np.argmax(vc > 0.5)]
    tcr = t[np.argmax((tilt >= 88) & (t > ttr))]
    seg = lambda a_, b_: (t >= a_) & (t < b_)     # noqa: E731
    first = lambda c: float(t[np.argmax(c & (t > tbt))] - tbt) if (c & (t > tbt)).any() else float("nan")  # noqa: E731
    tstop = tbt + first(V < 1.0)
    m, c, b, k = seg(ttr, tcr), seg(tcr, tbt), seg(tbt, tstop + 3), seg(ttr, tstop)
    rms = lambda v: float(np.sqrt(np.mean(v ** 2)))    # noqa: E731
    return {"transition_s": tcr - ttr, "tr_pitch_pk": th[m].max(), "tr_z_min": z[m].min(),
            "cr_z_rms": rms(z[c] - 30.0), "cr_V_rms": rms(V[c] - vc[c]), "cr_roll_rms": rms(roll[c]),
            "bt_pitch_pk": th[b].max(), "bt_z_min": z[b].min(), "bt_stop_s": tstop - tbt,
            "bt_to4": first(V < 4.0), "bt_to2": first(V < 2.0),
            "bt_travel": x[np.argmax(t >= tstop)] - x[np.argmax(t >= tbt)],
            "front_p95": np.percentile(fr[k], 95), "front_p99": np.percentile(fr[k], 99),
            "rear_p99": np.percentile(rr[k], 99), "elev_p99": np.percentile(np.abs(el[k]), 99), "fails": fails}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--decel_at", type=float, default=50.0)
    a = ap.parse_args()
    cols = None
    for p in a.runs:
        try:
            s = score(p, a.decel_at)
        except Exception as e:                      # noqa: BLE001 -- one bad run must not hide the others
            print(f"{p.split('/')[-1]}\tscoring stopped: {type(e).__name__}: {e}")
            continue
        if cols is None:
            cols = list(s)
            print("run\t" + "\t".join(cols))
        print(p.split("/")[-1] + "\t" + "\t".join(v if isinstance(v, str) else f"{v:.3f}" for v in s.values()))


if __name__ == "__main__":
    main()
