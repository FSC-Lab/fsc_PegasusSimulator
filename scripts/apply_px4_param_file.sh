#!/usr/bin/env bash
# Apply a "NAME VALUE" PX4 parameter file to a running PX4 SITL pxh> console via tmux send-keys
# (no param save: the launcher's PX4_PARAM_* environment re-applies the profile's values at every boot).
# usage: apply_px4_param_file.sh <tmux_session> <tmux_pane> <delay_seconds> <param_file>
set -euo pipefail
SESSION="$1"; PANE="$2"; DELAY="$3"; FILE="$4"
sleep "$DELAY"
while read -r name value _; do
  [[ -z "${name:-}" || "$name" == \#* ]] && continue
  tmux send-keys -t "$SESSION:$PANE" "param set $name $value" Enter
  sleep 0.2
done < "$FILE"
