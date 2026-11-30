#!/usr/bin/env python3
"""Mocap gaps in a bag, and which of them fell while a cascade was flying (Phase 4, 2026-11-02).

    python3 scripts/ana_mocap_gaps.py <bag> [<bag> ...] [--min 0.05]

Times are the bag's receive times (simulated time on a --use-sim-time bag). The cascade's part of the flight runs from
the first `active_controller` = cascade* to the next `geometric`; only a gap inside it can trip the cascade's
stale-state interlock (`state_stale_s` 0.2 s -> safe_hover, rotors up). Reads the db3 directly (no ROS needed).
"""
import argparse
import glob
import sqlite3

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--min", type=float, default=0.05, help="smallest gap reported, s")
    a = ap.parse_args()
    for b in a.bags:
        c = sqlite3.connect(glob.glob(b.rstrip("/") + "/*.db3")[0])
        tid = {n: i for i, n in c.execute("select id, name from topics")}
        t = np.array([r[0] for r in c.execute(
            "select timestamp from messages where topic_id=? order by timestamp", (tid["/uav_0/mocap"],))]) * 1e-9
        sw = [(r[0] * 1e-9, bytes(r[1])) for r in c.execute(
            "select timestamp, data from messages where topic_id=? order by timestamp",
            (tid.get("/uav_0/ground_station/active_controller", -1),))]
        changes, prev = [], None
        for ts, raw in sw:
            v = raw[8:].split(b"\0")[0].decode(errors="replace")   # CDR string: 4-byte header + 4-byte length
            if v != prev:
                changes.append((ts, v)); prev = v
        t_eng = next((ts for ts, v in changes if v.startswith("cascade")), None)
        t_back = next((ts for ts, v in changes if t_eng is not None and ts > t_eng and v == "geometric"), None)
        d = np.diff(t)
        k = np.flatnonzero(d > a.min)
        inside = [j for j in k if t_eng is not None and t_back is not None and t_eng <= t[j] < t_back]
        print(f"{b.rstrip('/').split('/')[-1]}: {len(t)} mocap, {len(k)} gaps > {1e3 * a.min:.0f} ms, "
              f"{len(inside)} while the cascade flew"
              + (f" (cascade {t_eng - t[0]:.1f}-{t_back - t[0]:.1f} s)" if t_eng and t_back else ""))
        for j in k:
            tag = "  <-- CASCADE FLYING" if j in inside else ""
            print(f"    {t[j] - t[0]:7.1f} s  {1e3 * d[j]:5.0f} ms{tag}")


if __name__ == "__main__":
    main()
