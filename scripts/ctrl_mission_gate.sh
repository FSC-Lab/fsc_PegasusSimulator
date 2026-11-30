#!/usr/bin/env bash
# The offline gate on the HIL straight mission, for each cascade variant (2026-11-02): the reference a HIL flight of
# that variant on the simulated clock is compared with. Same line as the tank cascade's reference (decel at 50 s, the
# outer's solve->publish lag, 75 s), each variant with its airframe_ctrl_gate.sh flags. Also warms each variant's JIT
# solver for the airframe file, so a launch does not compile one inside its constructor.
#
#   FSC_AIRFRAME_ID=<cfg> VTOL_TANK_KG=.. [VTOL_TANK_R/F1/ZETA/DX/DZ] bash scripts/ctrl_mission_gate.sh [variant..]
#   variants: cascade tank adaptive imu indi aindi (default: all); OUT=~/flight_bags/rtf_invariance/gate
#   score: python3 scripts/ana_gate_mission.py $OUT/<variant>.txt
# CPU only, no DDS -- but do not run it while a HIL flight is in the air (it changes the flight's real-time factor).
set -u
ROOT=/home/pieper/envs/fsc_PegasusSimulator
CTRL=$HOME/envs/fsc_autopilot_ros2-master
PKG=px4_vtol_direct_actuator/px4_vtol_direct_actuator
PY=$HOME/envs/isaac_env/bin/python3
: "${FSC_AIRFRAME_ID:?set FSC_AIRFRAME_ID to the airframe file}"
export FSC_AIRFRAME_ID
OUT=${OUT:-$HOME/flight_bags/rtf_invariance/gate}
mkdir -p "$OUT"
BASE="--l1 --ttr 10 --lat 0.03 --comp 0.049 --slosh"
IMU="--est mdob --noise_acc 0.02"
declare -A NODE=( [cascade]=nmpc_cascade_node.py [tank]=nmpc_cascade_tank_node.py
                  [adaptive]=nmpc_cascade_steso_node.py [imu]=nmpc_cascade_imu_node.py
                  [indi]=nmpc_cascade_indi_node.py [aindi]=nmpc_cascade_indi_node.py )
declare -A FLAGS=( [cascade]="$BASE" [tank]="$BASE" [adaptive]="$BASE --est steso"
                   [imu]="$BASE $IMU" [indi]="$BASE $IMU --indi_mode full --outer_fadapt 0"
                   [aindi]="$BASE $IMU --indi_mode full --outer_fadapt 1" )
MISSION="--outer_lag 0.03 --decel_at 50 --dur 75 --every 0.1 --seed 1"
cd "$CTRL"
for v in ${*:-cascade tank adaptive imu indi aindi}; do
  [ -n "${NODE[$v]+x}" ] || { echo "unknown variant $v"; exit 2; }
  echo "[mission_gate] $v: ${NODE[$v]} ${FLAGS[$v]} $MISSION"
  ( timeout 1800 $PY $PKG/${NODE[$v]} --test ${FLAGS[$v]} $MISSION > "$OUT/$v.txt" 2>&1 \
      || echo "[mission_gate] !! $v exited $? (see $OUT/$v.txt)" ) &
done
wait
/usr/bin/python3 "$ROOT/scripts/ana_gate_mission.py" "$OUT"/*.txt
