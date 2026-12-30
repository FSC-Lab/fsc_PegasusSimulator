#!/usr/bin/env bash
set -euo pipefail

# Outdoor (GPS/magnetometer) launcher for the T650 AERIAL MANIPULATOR with an RTX LIDAR
# (application/robotic_arm/09_px4_t650_aerial_manipulator_lidar.py, whose header lists the topics,
# the arm command and every override). The arm-carrying counterpart of start_t650_lidar.sh.
#
#   ./scripts/outdoor_sim/start_t650_aerial_manipulator_lidar.sh <machine_config> [lidar_model] [lidar_variant]
#
# PX4 flies the vehicle itself, on GPS: no external flight stack, no mocap, no MicroXRCEAgent, no arm
# stack. Take off from QGroundControl, or from the PX4 pane: commander takeoff
#
# With no display (e.g. plain SSH) it runs HEADLESS in the calling shell; with a display it opens a new
# terminal. A new terminal does not reliably inherit this shell's environment, so pass PEGASUS_*
# overrides with --in-terminal:
#   PEGASUS_MOTION_BVH=1 ./scripts/outdoor_sim/start_t650_aerial_manipulator_lidar.sh --in-terminal fsc_lab_machine

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common_config.sh"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/terminal_utils.sh"

IN_TERM=0
if [[ "${1:-}" == "--in-terminal" ]]; then
  IN_TERM=1
  shift
fi

if [[ $# -lt 1 || $# -gt 3 ]]; then
  echo "ERROR: usage: $0 <config_name> [lidar_model] [lidar_variant]" >&2
  cfg_usage "$0"
  exit 2
fi

if [[ $IN_TERM -eq 0 ]]; then
  if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    open_new_terminal "$0" --in-terminal "$@"
    exit 0
  fi
  export PEGASUS_HEADLESS="${PEGASUS_HEADLESS:-1}"
  echo "No display: running headless in this shell."
fi

CFG_NAME="$1"
[[ $# -ge 2 ]] && export PEGASUS_LIDAR_MODEL="$2"
[[ $# -ge 3 ]] && export PEGASUS_LIDAR_VARIANT="$3"

load_machine_config "$0" "$CFG_NAME"

# ---------------------------
# App and vehicle asset
# ---------------------------
# From THIS checkout, not the config's FSC_PEGASUS_ROOT: a machine can hold several checkouts.
PEGASUS_SCRIPT="$REPO_ROOT/application/robotic_arm/09_px4_t650_aerial_manipulator_lidar.py"
RVIZ_CONFIG="$REPO_ROOT/scripts/config/lidar_view.rviz"
[[ -f "$PEGASUS_SCRIPT" ]] || { echo "ERROR: Pegasus script not found: $PEGASUS_SCRIPT" >&2; exit 1; }

# The vehicle USD is not in git, so this checkout may lack it: fall back to the configured one.
AM_USD_REL="extensions/fsc_aerial_manipulation/fsc_aerial_manipulation/rotorcraft/assets/AM_xfwd.usda"
if [[ -z "${PEGASUS_AM_USD:-}" ]]; then
  for root in "$REPO_ROOT" "$FSC_PEGASUS_ROOT"; do
    if [[ -f "$root/$AM_USD_REL" ]]; then
      export PEGASUS_AM_USD="$root/$AM_USD_REL"
      break
    fi
  done
fi
[[ -f "${PEGASUS_AM_USD:-}" ]] || {
  echo "ERROR: vehicle asset AM_xfwd.usda not found in $REPO_ROOT or $FSC_PEGASUS_ROOT" >&2
  echo "       (under $AM_USD_REL). Set PEGASUS_AM_USD to a copy." >&2
  exit 1
}

# 06 refuses to start if the vehicle does not weigh this: MPC_THR_HOVER below is derived from it.
export PEGASUS_EXPECTED_TOTAL_MASS="${PEGASUS_EXPECTED_TOTAL_MASS:-3.746170}"

# Bake the overrides into the pane's command line: an already-running tmux server hands new panes
# ITS environment, not this shell's. Empty = the app's default.
ISAAC_ENV=""
for var in PEGASUS_LIDAR_MODEL PEGASUS_LIDAR_VARIANT PEGASUS_LIDAR_POS PEGASUS_LIDAR_RPY \
           PEGASUS_LIDAR_FULL_SCAN PEGASUS_LIDAR_LASERSCAN PEGASUS_LIDAR_SCENE PEGASUS_LIDAR_OBJECTS \
           PEGASUS_MOTION_BVH PEGASUS_SPAWN_POS PEGASUS_SPAWN_YAW PEGASUS_AM_USD \
           PEGASUS_ARM_COMMAND_MODE PEGASUS_ARM_SERVO_MODEL PEGASUS_EXPECTED_TOTAL_MASS \
           PEGASUS_HEADLESS PEGASUS_STEPS PEGASUS_PX4_LOCKSTEP; do
  printf -v ISAAC_ENV '%s%s=%q ' "$ISAAC_ENV" "$var" "${!var:-}"
done

# ---------------------------
# PX4: its own parameter profile
# ---------------------------
# PX4 saves parameters into its working directory. The other outdoor launchers share the default one,
# so this vehicle gets its own: its hover throttle must not leak into the bare T650, nor the reverse.
PX4_BUILD_DIR="$PX4_DIR/build/px4_sitl_default"
PX4_BIN="$PX4_BUILD_DIR/bin/px4"
PX4_ROOTFS_BASE="$PX4_BUILD_DIR/rootfs"
PX4_WORK_DIR="$PX4_BUILD_DIR/rootfs_fsc_outdoor_am_t650"
[[ -x "$PX4_BIN" && -d "$PX4_ROOTFS_BASE" ]] || {
  echo "ERROR: PX4 SITL is not built: $PX4_BIN" >&2
  echo "Run: make -C $PX4_DIR px4_sitl_default" >&2
  exit 1
}
if [[ ! -d "$PX4_WORK_DIR" ]]; then
  echo "Creating PX4 profile: $PX4_WORK_DIR"
  # Without the flight logs (tens of GB on some machines) and without the saved parameters, so it
  # starts from PX4's stock outdoor defaults. Built aside, so an interrupted copy is never reused.
  rm -rf "$PX4_WORK_DIR.partial"
  mkdir "$PX4_WORK_DIR.partial"
  tar -C "$PX4_ROOTFS_BASE" --exclude=./log --exclude='./parameters*' --exclude='./eeprom/parameters*' -cf - . |
    tar -C "$PX4_WORK_DIR.partial" -xf -
  mv "$PX4_WORK_DIR.partial" "$PX4_WORK_DIR"
fi

# Set on every start:
#   MC_*              the softened gains every vehicle with this rotor lag needs (apply_x650_px4_gains.sh)
#   MPC_THR_HOVER     3.746 kg on the T650 motors hovers at 0.62 (t650_params); PX4's default is 0.5
#   MPC_* limits      gentler than stock: the arm raises the inertia and shifts the centre of mass
#   MIS_TAKEOFF_ALT   QGroundControl's Takeoff dialog overrides it
TAKEOFF_ALT="${AM_LIDAR_TAKEOFF_ALT:-1.5}"
[[ "$TAKEOFF_ALT" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "ERROR: AM_LIDAR_TAKEOFF_ALT must be metres (got '$TAKEOFF_ALT')." >&2; exit 2; }
PX4_PARAMS="PX4_PARAM_MC_ROLLRATE_K=0.3 PX4_PARAM_MC_PITCHRATE_K=0.3 PX4_PARAM_MC_YAWRATE_K=0.3 \
PX4_PARAM_MC_ROLL_P=3.25 PX4_PARAM_MC_PITCH_P=3.25 PX4_PARAM_MC_YAW_P=1.4 \
PX4_PARAM_MPC_THR_HOVER=0.62 PX4_PARAM_MPC_XY_CRUISE=2.0 PX4_PARAM_MPC_XY_VEL_MAX=3.0 \
PX4_PARAM_MPC_VEL_MANUAL=3.0 PX4_PARAM_MPC_ACC_HOR=2.0 PX4_PARAM_MIS_TAKEOFF_ALT=$TAKEOFF_ALT"

echo "Code:  $REPO_ROOT"
echo "Drone: $PEGASUS_AM_USD"
echo "PX4:   $PX4_WORK_DIR"

SESSION="px4_isaac"
DELAY=2

tmux has-session -t "$SESSION" 2>/dev/null && tmux kill-session -t "$SESSION"

tmux new-session -d -s "$SESSION" -n "sim" "
cd \"$PX4_DIR\" || { echo 'PX4_DIR not found'; exec bash; }
echo 'Starting PX4 SITL (AM-T650, outdoor GPS profile)...'
PX4_SYS_AUTOSTART=10016 PX4_SIM_MODEL=iris PX4_UXRCE_DDS_NS=uav_0 $PX4_PARAMS \"$PX4_BIN\" -i 0 -w \"$PX4_WORK_DIR\"
echo 'PX4 SITL exited.'
tmux kill-pane -t \"$SESSION:0.1\" 2>/dev/null
exec bash
"

tmux split-window -h -t "$SESSION":0 "
echo 'Waiting $DELAY sec for PX4...'
sleep $DELAY
echo 'Launching Isaac Sim (AM-T650 + RTX LIDAR)...'
echo 'View it: rviz2 -d $RVIZ_CONFIG --ros-args -p use_sim_time:=true'
$ISAAC_ENV \"$ISAAC_PY\" \"$PEGASUS_SCRIPT\"
echo 'Isaac Sim exited.'
tmux kill-pane -t \"$SESSION:0.0\" 2>/dev/null
exec bash
"

tmux select-layout -t "$SESSION":0 even-horizontal
tmux attach-session -t "$SESSION"
