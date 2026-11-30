#!/usr/bin/env bash
# The real-time-factor invariance test (2026-11-02): the SAME mission on the plan aircraft at two simulator speeds,
# each a full launch -> fly -> score -> teardown (run_slosh_flight.sh), then scored in PLANT time by
# scripts/ana_rtf_invariance.py. With every loop process on the simulator's clock (SIM_TIME=1) the outcome and the
# tracking must agree across the two speeds within run-to-run scatter; on the wall clock they must not.
#
#   bash scripts/rtf_invariance.sh <tag> <SIM_TIME 0|1> <SIM_THROTTLE_MS or 0> <repeats> [CRUISE_T]
#
# VARIANT=tank|cascade|adaptive|imu|indi|aindi (default tank = the runs of 2026-11-02 morning) picks the cascade that
# flies; only its window is started (airframe_ctrl_gate.sh's names). The rows / bags then say ctrl= and node=.
# Run with the sandbox DISABLED (it launches and tears down the HIL stack). Results: rows in
# ~/flight_bags/slosh/results.tsv named rtf_<tag>_*, the bag list in ~/flight_bags/rtf_invariance/<tag>.bags.
set -u
ROOT=/home/pieper/envs/fsc_PegasusSimulator
TAG=$1; ST=$2; THR=$3; REP=$4; CT=${5:-40}
OUT=$HOME/flight_bags/rtf_invariance; mkdir -p "$OUT"
PKG=$HOME/envs/fsc_autopilot_ros2-master/px4_vtol_direct_actuator/px4_vtol_direct_actuator
case "${VARIANT:-tank}" in
  tank)     VENV="CTRL=cascade ADAPTIVE=0 INDI=0 AINDI=0" ;;
  cascade)  VENV="CTRL=cascade CASC_NODE_PY=base ADAPTIVE=0 INDI=0 AINDI=0" ;;
  adaptive) VENV="CTRL=cascade_adaptive ADAPTIVE=1 CASC_EST=steso INDI=0 AINDI=0" ;;
  imu)      VENV="CTRL=cascade_adaptive ADAPTIVE=1 ADAPTIVE_NODE_PY=$PKG/nmpc_cascade_imu_node.py CASC_EST=mdob INDI=0 AINDI=0" ;;
  indi)     VENV="CTRL=cascade_indi INDI=1 ADAPTIVE=0 AINDI=0" ;;
  aindi)    VENV="CTRL=cascade_aindi AINDI=1 ADAPTIVE=0 INDI=0" ;;
  *) echo "unknown VARIANT ${VARIANT}"; exit 2 ;;
esac
for i in $(seq 1 "$REP"); do
  LASTBAG=$(grep -o 'bag=[^ ]*' "$HOME/flight_bags/LAUNCH_LOG.txt" | tail -1 | cut -d= -f2)
  echo "=== $TAG run $i/$REP: ${VARIANT:-tank} SIM_TIME=$ST SIM_THROTTLE_MS=$THR CRUISE_T=$CT ==="
  # the run's real-time factor, measured beside it (a --use-sim-time bag holds no wall time)
  bash -c "source $ROOT/scripts/rosenv.sh; exec /usr/bin/python3 $ROOT/scripts/clock_rtf_sampler.py $OUT/${TAG}_$i.rtf.csv" >/dev/null 2>&1 &
  SAMPLER=$!
  # FRAME_LOGS=1: scene 03's per-frame timing log for this run (Phase 4's acceptance; scripts/ana_frame_log.py)
  SIM_FRAME_LOG=$([ "${FRAME_LOGS:-0}" = 1 ] && echo "$OUT/${TAG}_$i.frames.csv" || echo "${SIM_FRAME_LOG:-}") \
  SIM_TIME=$ST SIM_THROTTLE_MS=$([ "$THR" = 0 ] && echo "" || echo "$THR") \
  FSC_AIRFRAME_ID=$HOME/envs/fsc_autopilot_ros2-master/px4_vtol_direct_actuator/px4_vtol_direct_actuator/airframe_plan_A.cfg \
  VTOL_TANK=slosh VTOL_TANK_KG=0.8 VTOL_TANK_R=0.10 VTOL_TANK_F1=1.10 VTOL_TANK_ZETA=0.006 VTOL_TANK_DX=0 VTOL_TANK_DZ=-0.076 \
  DIST=800 CRUISE_T=$CT ATTEMPTS=2 NAME="rtf_${TAG}_$i" \
    env $VENV bash "$ROOT/scripts/run_slosh_flight.sh" 2>&1 | tee "$OUT/${TAG}_$i.log"
  kill "$SAMPLER" 2>/dev/null; wait "$SAMPLER" 2>/dev/null
  # only a bag this run launched: a launch refused before READY writes no LAUNCH_LOG line, and the last one is then
  # the PREVIOUS flight's (2026-11-02: two refused launches were listed with another variant's bag)
  NEWBAG=$(grep -o 'bag=[^ ]*' "$HOME/flight_bags/LAUNCH_LOG.txt" | tail -1 | cut -d= -f2)
  if [ -n "$NEWBAG" ] && [ "$NEWBAG" != "${LASTBAG:-}" ]; then echo "$NEWBAG" >> "$OUT/$TAG.bags"; else echo "=== $TAG run $i: no new bag (the launch never reached READY)"; fi
  /usr/bin/python3 "$ROOT/scripts/clock_rtf_sampler.py" --summary "$OUT/${TAG}_$i.rtf.csv"
  [ -s "$OUT/${TAG}_$i.frames.csv" ] && /usr/bin/python3 "$ROOT/scripts/ana_frame_log.py" "$OUT/${TAG}_$i.frames.csv"
done
echo "=== $TAG done: $(wc -l < "$OUT/$TAG.bags") bags in $OUT/$TAG.bags ==="
