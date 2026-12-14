#!/usr/bin/env bash
# Starts tracker.py with the settings in field.env. Run by the tracker-field service on boot;
# can also be run by hand to try the field settings: bash scripts/run_field.sh
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"

ENV_FILE="${FIELD_ENV:-$REPO/field.env}"     # tests point these two elsewhere
LOG_DIR="${FIELD_LOG_DIR:-logs/field}"
if [[ ! -f "$ENV_FILE" ]]; then
  echo "run_field: no $ENV_FILE, auto-start is off (cp deployment/field.env.example field.env)"
  exit 0
fi
CAMERA=imx519_78; MODEL=""; PROFILE=pedestrian; CONNECT=/dev/ttyAMA0
NO_FLY=1; RECORD_SEGMENT_S=60; EXTRA_ARGS=""
# shellcheck disable=SC1091
source "$ENV_FILE"

PY=python3
[[ -x venv/bin/python3 ]] && PY=venv/bin/python3
PY="${TRACKER_PY:-$PY}"          # tests substitute a stand-in

# The UART and the Hailo appear a little after boot: wait up to 30 s, then start anyway
# (tracker.py reports what is missing, and the service restarts it).
for _ in $(seq "${FIELD_WAIT_S:-30}"); do
  [[ -e "$CONNECT" || "$CONNECT" == *:* ]] && [[ -e /dev/hailo0 ]] && break
  sleep 1
done

ARGS=(tracker.py --source csi:0 --camera "$CAMERA" --profile "$PROFILE" --connect "$CONNECT"
      --no-display --status-text)
[[ -n "$MODEL" ]] && ARGS+=(--model "$MODEL")
[[ "$NO_FLY" == "1" ]] && ARGS+=(--no-fly)

if [[ "${RECORD_SEGMENT_S:-0}" != "0" ]]; then
  mkdir -p "$LOG_DIR"
  # The Pi has no clock battery: date is wrong without network, so number the flights instead.
  N=$(( $(cat "$LOG_DIR/.counter" 2>/dev/null || echo 0) + 1 ))
  echo "$N" > "$LOG_DIR/.counter"
  FLIGHT="flight_$(printf %04d "$N")"
  # the run CSV (logs/runs/) carries the same flight number as the videos
  ARGS+=(--record "$LOG_DIR/$FLIGHT.mp4" --record-segment-s "$RECORD_SEGMENT_S" --run-log-name "$FLIGHT")
fi

# shellcheck disable=SC2206
[[ -n "$EXTRA_ARGS" ]] && ARGS+=($EXTRA_ARGS)
echo "run_field: $PY ${ARGS[*]}"
exec "$PY" "${ARGS[@]}"
