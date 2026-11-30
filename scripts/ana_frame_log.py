#!/usr/bin/env python3
"""Score a SIM_FRAME_LOG (scene 03's per-frame CSV: wall_s, sim_s, work_ms) for Phase 4's acceptance.

    python3 scripts/ana_frame_log.py LOG.csv [--skip 60] [--window 10]

Prints, over the run (the first --skip wall seconds dropped: boot and EKF settle):
  * RTF overall and over --window s wall windows (min / p5 / mean) -- "sustained" is the minimum window;
  * the frame's simulated length (physics steps x dt per render) and its WORK (the step itself, before any
    real-time sleep): p50 / p99 / worst, and the share of frames whose work exceeded their simulated length
    -- a frame like that cannot be paced to real time, whatever the pacer does;
  * with SIM_REALTIME=1: how far the simulation fell behind the wall (the pacer re-anchors on a late frame and
    never sprints, so lateness accumulates as a deficit) -- total deficit and the share of time running late.
"""
import argparse
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--skip", type=float, default=60.0, help="wall seconds dropped at the start")
    ap.add_argument("--window", type=float, default=10.0, help="RTF window, wall seconds")
    a = ap.parse_args()
    d = np.genfromtxt(a.log, delimiter=",", names=True)
    w, s, work = d["wall_s"], d["sim_s"], d["work_ms"] * 1e-3
    paced = "pace_sleep_ms" in d.dtype.names and np.nansum(d["pace_sleep_ms"]) > 0.0
    if paced:                                         # SIM_REALTIME=step sleeps INSIDE the step: take it back out
        work = work - d["pace_sleep_ms"] * 1e-3
    keep = (w - w[0] >= a.skip) & np.r_[False, np.diff(s) > 0]       # drop boot, and frames that advanced no time
    i = np.flatnonzero(keep)
    if len(i) < 10:
        raise SystemExit("too few frames after --skip")
    dw = np.diff(w)[i - 1]                                              # wall from the previous frame's end
    ds = np.diff(s)[i - 1]                                              # the frame's simulated length
    wk = work[i]
    T = w[i[-1]] - w[i[0] - 1]
    S = s[i[-1]] - s[i[0] - 1]
    print(f"{a.log}: {len(i)} frames over {T:.0f} s wall / {S:.0f} s sim, RTF {S / T:.3f}")
    edges = np.arange(w[i[0] - 1], w[i[-1]], a.window)
    rtf = []
    for k in range(len(edges) - 1):
        m = (w[i] > edges[k]) & (w[i] <= edges[k + 1])
        if m.sum() > 2:
            rtf.append(ds[m].sum() / dw[m].sum())
    rtf = np.array(rtf)
    print(f"  RTF {a.window:.0f} s windows: min {rtf.min():.3f}  p5 {np.percentile(rtf, 5):.3f}  mean {rtf.mean():.3f}"
          f"  max {rtf.max():.3f}  ({len(rtf)} windows)")
    sl = np.median(ds)
    print(f"  frame sim length: median {1e3 * sl:.1f} ms ({1e3 * ds.min():.1f}-{1e3 * ds.max():.1f})")
    print(f"  frame WORK ms: p50 {1e3 * np.median(wk):.2f}  p99 {1e3 * np.percentile(wk, 99):.2f}  "
          f"p99.9 {1e3 * np.percentile(wk, 99.9):.2f}  worst {1e3 * wk.max():.2f}")
    over = wk > ds + 1e-9
    print(f"  frames whose work exceeded their sim length: {100 * over.mean():.2f}%  "
          f"(work / sim length p99 {np.percentile(wk / ds, 99):.2f})")
    if paced:
        beh = d["pace_behind_ms"][i] * 1e-3
        print(f"  per-step pacer: frame work above is net of its sleep; how far the simulation ran BEHIND real time "
              f"within a frame: p50 {1e3 * np.median(beh):.1f}  p99 {1e3 * np.percentile(beh, 99):.1f}  worst {1e3 * beh.max():.1f} ms")
    if "step_max_ms" in d.dtype.names and not paced:
        n, smean, smax = d["steps"][i], d["step_mean_ms"][i] * 1e-3, d["step_max_ms"][i] * 1e-3
        dt = np.median(ds / np.maximum(n, 1))                            # the physics step
        m = n > 1
        render = wk[m] - smean[m] * (n[m] - 1)                           # the frame's one gap that is not a pure step
        print(f"  physics step {1e3 * dt:.1f} ms, {np.median(n):.0f} per frame: step wall mean {1e3 * smean[m].mean():.2f} ms; "
              f"each frame's WORST step p50 {1e3 * np.median(smax[m]):.2f}  p99 {1e3 * np.percentile(smax[m], 99):.2f}  "
              f"worst {1e3 * smax[m].max():.2f} ms (p99 of every step <= that p99)")
        print(f"  frames whose worst step exceeded the physics step: {100 * np.mean(smax[m] > dt):.2f}%;  "
              f"the step that carries the render (+ kit): p50 {1e3 * np.median(render):.2f}  p99 {1e3 * np.percentile(render, 99):.2f} ms")
    try:
        st = np.genfromtxt(a.log + ".steps.csv", delimiter=",", names=True)
    except OSError:
        st = None
    if st is not None and len(st) > 100:
        k0 = int(len(st) * (i[0] / len(w)))                              # the same --skip, by proportion of the run
        comp = (st["gap_ms"] - st["sleep_ms"])[k0:] * 1e-3              # each step's own work, net of any pacer sleep
        first = st["first_of_frame"][k0:] > 0
        dt = np.median(ds) / max(1, round(np.median(ds) / 0.004))
        c, r = comp[~first], comp[first]
        print(f"  EVERY physics step ({len(c)}; the {len(r)} that also carry a render reported apart): "
              f"p50 {1e3 * np.median(c):.2f}  p99 {1e3 * np.percentile(c, 99):.2f}  p99.9 {1e3 * np.percentile(c, 99.9):.2f}  "
              f"worst {1e3 * c.max():.2f} ms against the {1e3 * dt:.1f} ms step; over it: {100 * np.mean(c > dt):.2f}%")
        print(f"  steps that carry the render (+ kit): p50 {1e3 * np.median(r):.2f}  p99 {1e3 * np.percentile(r, 99):.2f} ms; "
              f"ALL steps p99 {1e3 * np.percentile(comp, 99):.2f} ms")
    late = dw > ds * 1.02 + 1e-4                                         # wall between frame ends > the frame's sim
    deficit = np.clip(dw - ds, 0.0, None)[late].sum()
    print(f"  frames that ended late: {100 * late.mean():.2f}%  deficit {deficit:.2f} s over the run "
          f"({100 * deficit / T:.2f}% of wall)")


if __name__ == "__main__":
    main()
