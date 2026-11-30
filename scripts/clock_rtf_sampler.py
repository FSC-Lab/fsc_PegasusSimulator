"""Log the simulator's real-time factor during a run: one (wall time, /clock) row per wall second, to a CSV.

    python3 scripts/clock_rtf_sampler.py OUT.csv          # runs until killed; tolerant of a stack coming and going

A bag recorded with --use-sim-time (SIM_TIME=1) holds only simulated time, so the RTF of the run has to be
measured beside it. scripts/rtf_invariance.sh runs this for every flight; summarise with --summary OUT.csv.
"""
import sys
import time


def summary(path):
    rows = [tuple(map(float, ln.split(","))) for ln in open(path) if ln.strip() and not ln.startswith("wall")]
    rows = [r for r in rows if r[1] > 0.0]
    cut = max([k for k in range(1, len(rows)) if rows[k][1] < rows[k - 1][1]], default=0)
    rows = rows[cut:]                       # the last stack only: a retry restarts /clock from zero
    moving = [k for k in range(1, len(rows)) if rows[k][1] > rows[k - 1][1]]
    if moving:                              # drop the flat tail after the teardown (and a flat head)
        rows = rows[moving[0] - 1: moving[-1] + 1]
    if len(rows) < 3:
        print(f"{path}: too few samples"); return
    w = [r[0] for r in rows]; s = [r[1] for r in rows]
    win = [(s[k + 10] - s[k]) / (w[k + 10] - w[k]) for k in range(0, len(rows) - 10, 10) if s[k + 10] > s[k]]
    print(f"{path}: RTF {(s[-1] - s[0]) / (w[-1] - w[0]):.3f} over {w[-1] - w[0]:.0f} s wall; "
          f"10 s windows mean {sum(win) / max(len(win), 1):.3f} min {min(win) if win else float('nan'):.3f}")


def main():
    if sys.argv[1] == "--summary":
        for p in sys.argv[2:]:
            summary(p)
        return
    import rclpy
    from rosgraph_msgs.msg import Clock
    rclpy.init()
    node = rclpy.create_node("clock_rtf_sampler")
    last = {"t": 0.0}
    node.create_subscription(Clock, "/clock", lambda m: last.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
    with open(sys.argv[1], "a") as f:
        f.write("wall,sim\n")
        nxt = time.time()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.time() >= nxt:
                f.write(f"{time.time():.3f},{last['t']:.6f}\n"); f.flush()
                nxt += 1.0


if __name__ == "__main__":
    main()
