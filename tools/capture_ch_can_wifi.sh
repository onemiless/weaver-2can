#!/bin/bash
set -euo pipefail

WIFI_DEVICE="${WIFI_DEVICE:-en0}"
T2CAN_PASSWORD="${T2CAN_PASSWORD:-12345678}"
OUTPUT_ROOT="${OUTPUT_ROOT:-artifacts}"
HOST="${T2CAN_HOST:-192.168.4.1}"

current_ssid() {
  ipconfig getsummary "$WIFI_DEVICE" 2>/dev/null |
    awk -F' : ' '/ SSID : / {print $2; exit}'
}

ORIGINAL_SSID="${ORIGINAL_SSID:-$(current_ssid)}"
ORIGINAL_IP="$(ipconfig getifaddr "$WIFI_DEVICE" 2>/dev/null || true)"
if [[ -z "$ORIGINAL_SSID" ]]; then
  echo "Cannot record the current SSID; refusing to switch networks." >&2
  exit 2
fi

if [[ -z "${T2CAN_SSID:-}" ]]; then
  T2CAN_SSID="$(system_profiler SPAirPortDataType |
    awk -F: '/^[[:space:]]+T2CAN-[^:]*:$/ {gsub(/^[[:space:]]+|:$/, "", $1); print $1; exit}')"
fi
if [[ -z "$T2CAN_SSID" ]]; then
  echo "No T2CAN access point found; original Wi-Fi is unchanged." >&2
  exit 3
fi

restore_wifi() {
  local status=$?
  echo "Restoring Wi-Fi: $ORIGINAL_SSID"
  networksetup -setairportnetwork "$WIFI_DEVICE" "$ORIGINAL_SSID" >/dev/null 2>&1 || true
  for _ in {1..30}; do
    if [[ "$(current_ssid)" == "$ORIGINAL_SSID" ]]; then
      echo "Wi-Fi restored: $ORIGINAL_SSID"
      return "$status"
    fi
    sleep 1
  done
  echo "WARNING: could not confirm restoration of $ORIGINAL_SSID" >&2
  return 1
}
trap restore_wifi EXIT

TIMESTAMP="$(date +%Y%m%d-%H%M%S)"
OUTPUT_DIR="${OUTPUT_DIR:-$OUTPUT_ROOT/ch-can-eap-$TIMESTAMP}"
mkdir -p "$OUTPUT_DIR"
{
  echo "timestamp=$TIMESTAMP"
  echo "t2can_ssid=$T2CAN_SSID"
  echo "original_ssid=$ORIGINAL_SSID"
  echo "original_ip=$ORIGINAL_IP"
  echo "host=$HOST"
} > "$OUTPUT_DIR/metadata.txt"

echo "Connecting to T2CAN: $T2CAN_SSID"
networksetup -setairportnetwork "$WIFI_DEVICE" "$T2CAN_SSID" "$T2CAN_PASSWORD"

ready=0
for _ in {1..30}; do
  if curl -fsS --connect-timeout 1 --max-time 2 "http://$HOST/api/profile/status" -o "$OUTPUT_DIR/profile-status.json"; then
    ready=1
    break
  fi
  sleep 1
done
if [[ "$ready" != 1 ]]; then
  echo "T2CAN API did not become ready; original Wi-Fi will be restored." >&2
  exit 4
fi

download() {
  local endpoint="$1"
  local filename="$2"
  echo "Capturing $endpoint"
  curl -fsS --connect-timeout 2 --max-time 20 "http://$HOST$endpoint" -o "$OUTPUT_DIR/$filename"
}

post() {
  local endpoint="$1"
  local filename="$2"
  echo "Requesting $endpoint"
  curl -fsS --connect-timeout 2 --max-time 20 -X POST "http://$HOST$endpoint" -o "$OUTPUT_DIR/$filename"
}

case "${RESTORE_STATE:-keep}" in
  off|on)
    post "/api/features/tlssc-restore?enabled=$([[ "$RESTORE_STATE" == on ]] && echo 1 || echo 0)" restore-state.json
    ;;
  keep) ;;
  *) echo "RESTORE_STATE must be keep, off or on" >&2; exit 6 ;;
esac

if [[ "${RAW_CAPTURE:-1}" == 1 ]]; then
  post /api/researchcapture/reset researchcapture-reset.json
  post '/api/researchcapture/mode?mode=RAW_TRANSITION' researchcapture-mode.json
  post '/api/researchcapture/start?slot=A&label=EAP_ACTIVE' researchcapture-start.json
  raw_done=0
  for _ in {1..20}; do
    sleep 1
    curl -fsS --connect-timeout 1 --max-time 3 "http://$HOST/api/researchcapture/stats" -o "$OUTPUT_DIR/researchcapture-live.json"
    if python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); sys.exit(0 if d.get("completedSegments",0)>0 and not d.get("capturing",True) else 1)' "$OUTPUT_DIR/researchcapture-live.json"; then
      raw_done=1
      break
    fi
  done
  if [[ "$raw_done" != 1 ]]; then
    echo "Raw capture did not complete; original Wi-Fi will be restored." >&2
    exit 5
  fi
fi

for sample in 1 2; do
  download /api/features/status "features-status-$sample.json"
  download /api/das/stats "das-status-$sample.json"
  download /api/summon/stats "summon-status-$sample.json"
  download /api/r79/stats "r79-status-$sample.json"
  download /api/system/stats "system-status-$sample.json"
  if [[ "$sample" == 1 ]]; then sleep 3; fi
done

download /api/system/canb-tx.csv canb-tx.csv
download /api/system/boot-capture.csv boot-capture.csv
download /api/researchcapture/stats researchcapture-status.json
download /api/researchcapture/log.csv researchcapture-log.csv || true

echo "Capture saved to $OUTPUT_DIR"
