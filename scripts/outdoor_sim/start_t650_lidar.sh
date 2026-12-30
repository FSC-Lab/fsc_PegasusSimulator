#!/usr/bin/env bash
set -euo pipefail

# Outdoor (GPS/magnetometer, standard none_iris PX4 profile) launcher for the LIDAR-localization
# baseline: the T650 with an RTX LIDAR in a mesh scene
# (application/px4_base/08_px4_single_drone_t650_lidar.py, whose header lists the topics and every
# override). PX4 flies on GPS from QGroundControl; the LIDAR is passive.
#
#   ./scripts/outdoor_sim/start_t650_lidar.sh <machine_config> [lidar_model] [lidar_variant]
#
# e.g.  start_t650_lidar.sh fsc_lab_machine
#       start_t650_lidar.sh fsc_lab_machine Example_Rotary_2D
#       start_t650_lidar.sh fsc_lab_machine OS1 OS1_REV7_128ch10hz1024res
#
# The model is an ARGUMENT because a new terminal does not reliably inherit this shell's
# environment. For the other PEGASUS_* overrides run with --in-terminal, in the current terminal:
#   PEGASUS_MOTION_BVH=1 ./scripts/outdoor_sim/start_t650_lidar.sh --in-terminal fsc_lab_machine

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common_config.sh"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/terminal_utils.sh"

# ---------------------------
# New-terminal relaunch logic
# ---------------------------
IN_TERM=0
if [[ "${1:-}" == "--in-terminal" ]]; then
  IN_TERM=1
  shift
fi

if [[ $# -lt 1 || $# -gt 3 ]]; then
  echo "ERROR: usage: $0 <config_name> [lidar_model] [lidar_variant]"
  cfg_usage "$0"
  exit 2
fi

if [[ $IN_TERM -eq 0 ]]; then
  open_new_terminal "$0" --in-terminal "$@"
  exit 0
fi

CFG_NAME="$1"
[[ $# -ge 2 ]] && export PEGASUS_LIDAR_MODEL="$2"
[[ $# -ge 3 ]] && export PEGASUS_LIDAR_VARIANT="$3"

load_machine_config "$0" "$CFG_NAME"

# Hard-coded relative path (same on all machines).
PEGASUS_SCRIPT_REL="application/px4_base/08_px4_single_drone_t650_lidar.py"
PEGASUS_SCRIPT="${FSC_PEGASUS_ROOT}/${PEGASUS_SCRIPT_REL}"
RVIZ_CONFIG="${FSC_PEGASUS_ROOT}/scripts/config/lidar_view.rviz"

[[ -f "$PEGASUS_SCRIPT" ]] || { echo "ERROR: Pegasus script not found: $PEGASUS_SCRIPT" >&2; exit 1; }

# Bake the overrides into the pane's command line: an already-running tmux server hands new panes
# ITS environment, not this shell's. Empty = the script's default.
ISAAC_ENV=""
for var in PEGASUS_LIDAR_MODEL PEGASUS_LIDAR_VARIANT PEGASUS_LIDAR_POS PEGASUS_LIDAR_RPY \
           PEGASUS_LIDAR_FULL_SCAN PEGASUS_LIDAR_LASERSCAN PEGASUS_LIDAR_SCENE PEGASUS_LIDAR_OBJECTS \
           PEGASUS_MOTION_BVH PEGASUS_SPAWN_POS PEGASUS_SPAWN_YAW \
           PEGASUS_HEADLESS PEGASUS_STEPS PEGASUS_PX4_LOCKSTEP; do
  printf -v ISAAC_ENV '%s%s=%q ' "$ISAAC_ENV" "$var" "${!var:-}"
done

# ================================
# Hard-coded PX4 / tmux config
# ================================
SESSION="px4_isaac"
DELAY=2
PX4_UXRCE_DDS_NS="uav_0"
MAVLINK_REMOTE="127.0.0.1"
MAVLINK_PORT="14540"
PX4_TARGET="none_iris"

# Kill old session if it exists
tmux has-session -t "$SESSION" 2>/dev/null && tmux kill-session -t "$SESSION"

tmux new-session -d -s "$SESSION" -n "sim" "
cd \"$PX4_DIR\" || { echo 'PX4_DIR not found'; exec bash; }
echo 'Starting PX4 SITL (hardcoded config)...'
PX4_UXRCE_DDS_NS=$PX4_UXRCE_DDS_NS make px4_sitl $PX4_TARGET \
  mavlink_udp_remote:=$MAVLINK_REMOTE \
  mavlink_udp_port:=$MAVLINK_PORT
echo 'PX4 SITL exited.'
tmux kill-pane -t \"$SESSION:0.1\" 2>/dev/null
exec bash
"

tmux split-window -h -t "$SESSION":0 "
echo 'Waiting $DELAY sec for PX4...'
sleep $DELAY
echo 'Launching Isaac Sim (T650 + RTX LIDAR)...'
echo 'View it: rviz2 -d $RVIZ_CONFIG --ros-args -p use_sim_time:=true'
$ISAAC_ENV \"$ISAAC_PY\" \"$PEGASUS_SCRIPT\"
echo 'Isaac Sim exited.'
tmux kill-pane -t \"$SESSION:0.0\" 2>/dev/null
exec bash
"

# Same rate/attitude gain tuning as every other X650-geometry vehicle (X650, T650): the rotor
# spin-up lag model cannot fly on none_iris's stock gains.
"$SCRIPT_DIR/apply_x650_px4_gains.sh" "$SESSION" "0.0" 8 &

# Takeoff altitude, set on every launch because PX4 autosaves it into the shared none_iris rootfs
# (the gate and arena launchers set their own). 1.5 m keeps the added boxes (0.8 - 2.8 m) in view.
# QGroundControl's Takeoff dialog has its own altitude field that overrides it.
LIDAR_TAKEOFF_ALT="${LIDAR_TAKEOFF_ALT:-1.5}"
(
  sleep 12
  tmux send-keys -t "$SESSION:0.0" "param set MIS_TAKEOFF_ALT $LIDAR_TAKEOFF_ALT" Enter
) &

tmux select-layout -t "$SESSION":0 even-horizontal
tmux attach-session -t "$SESSION"
