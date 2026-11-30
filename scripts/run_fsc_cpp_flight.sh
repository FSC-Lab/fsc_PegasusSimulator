#!/usr/bin/env bash
# One C++ FSC autopilot flight, launch to score (2026-11-02): fresh stack (start_vtol_fsc_hil.sh, no GS) -> wait for the
# launcher's verified PX4 parameter set and PX4's preflight -> fly_fsc_cpp.py's mission -> tear down -> score the bag
# (ana_fsc_bag.py). The clock and Phase 4 knobs (SIM_TIME, SIM_REALTIME, ...) pass through the environment; with
# SIM_TIME=1 the driver runs with --sim-time. Default: the CAD airframe file + the 0.502 kg tank, the mission of the
# 2026-10-29 reference flight (bag fsc_20261029_095949): climb to 5 m, 10 m out and back, 15 s holds.
#
#   [SIM_TIME=1 ...] NAME=x bash scripts/run_fsc_cpp_flight.sh [extra fly_fsc_cpp.py args]
#
# Run with the sandbox DISABLED (it launches and tears down the HIL stack).
set -u
ROOT=/home/pieper/envs/fsc_PegasusSimulator
BAG_DIR=${BAG_DIR:-$HOME/flight_bags/fsc_cpp}
TAG=${NAME:-fsc}
AF=${FSC_AIRFRAME_ID:-$HOME/envs/fsc_autopilot_ros2-master/px4_vtol_direct_actuator/px4_vtol_direct_actuator/airframe_id.cfg}
CFG=${FSC_CFG_DIR:-$BAG_DIR/config_$(basename "$AF" .cfg)}
LOG=$BAG_DIR/fly_${TAG}_$(date +%H%M%S).log
say(){ echo "[run_fsc $(date +%H:%M:%S)] $*" | tee -a "$LOG"; }
export FSC_AIRFRAME_ID=$AF VTOL_SLOSH=${VTOL_SLOSH:-1} VTOL_TANK=${VTOL_TANK:-slosh} VTOL_TANK_KG=${VTOL_TANK_KG:-0.502}
export GS=0 ATTACH=0
bash "$ROOT/scripts/kill_hil.sh" >/dev/null 2>&1 || true
say "launch: SIM_TIME=${SIM_TIME:-0} realtime=${SIM_REALTIME:-} render_hz=${SIM_RENDER_HZ:-} af=$(basename "$AF") water=$VTOL_TANK_KG"
bash "$ROOT/scripts/start_vtol_fsc_hil.sh" --here pieper_machine >> "$LOG" 2>&1 || { say "launch failed"; exit 2; }
STAMP=$(tail -1 "$BAG_DIR/LAUNCH_LOG.txt" | cut -d' ' -f1); STAMP=${STAMP#fsc_}
for i in $(seq 1 120); do                       # the 8-params window: verified set, then PX4's own preflight
  [ -f "$CFG/px4_params.verified" ] && [ -s "$CFG/px4_preflight.txt" ] && [ "$CFG/px4_preflight.txt" -nt "$CFG/px4_params.verified" ] && break
  sleep 5
done
[ -f "$CFG/px4_params.verified" ] || { say "!! PX4 parameters never verified -- not flying"; bash "$ROOT/scripts/kill_hil.sh" >/dev/null 2>&1; exit 2; }
say "PX4: $(tail -1 "$CFG/px4_preflight.txt")"
ST=""; [ "${SIM_TIME:-0}" = 1 ] && ST="--sim-time"
bash -c "source $ROOT/scripts/rosenv.sh; exec ~/envs/isaac_env/bin/python3 $ROOT/scripts/fly_fsc_cpp.py --cfg '$CFG' \
  --isaac_log '$BAG_DIR/isaac_$STAMP.log' --alt 5 --wp 10,0 --wp 0,0 --hold 15 $ST $*" 2>&1 | tee -a "$LOG"
RC=${PIPESTATUS[0]}
sleep 3
bash "$ROOT/scripts/kill_hil.sh" >/dev/null 2>&1 || true
say "flight exited $RC; bag $BAG_DIR/fsc_$STAMP"
bash -c "source $ROOT/scripts/rosenv.sh; exec ~/envs/isaac_env/bin/python3 $ROOT/scripts/ana_fsc_bag.py '$BAG_DIR/fsc_$STAMP'" 2>&1 | tee -a "$LOG"
exit "$RC"
