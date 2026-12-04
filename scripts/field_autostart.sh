#!/usr/bin/env bash
# Field auto-start for the tracker on the Raspberry Pi. Nothing here runs unless you call it.
#
#   bash scripts/field_autostart.sh install     # install the service (starts on boot while field.env exists)
#   bash scripts/field_autostart.sh remove      # uninstall it: the Pi is back to manual runs only
#   bash scripts/field_autostart.sh status      # is it running? last log lines
#   bash scripts/field_autostart.sh stop|start  # pause it for bench/HITL work (camera and UART are freed)
#   bash scripts/field_autostart.sh log         # follow the tracker output live (Ctrl+C to leave)
#   bash scripts/field_autostart.sh hotspot-on PASSWORD [CHANNEL]   # Pi Wi-Fi hotspot on 5 GHz (default ch 149)
#   bash scripts/field_autostart.sh hotspot-off                     # back to joining your normal Wi-Fi
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UNIT=tracker-field
AP=tracker-ap

case "${1:-}" in
  install)
    [[ -f "$REPO/field.env" ]] || { cp "$REPO/deployment/field.env.example" "$REPO/field.env";
                                    echo "Created $REPO/field.env from the example: check it."; }
    sed -e "s#@USER@#$(id -un)#g" -e "s#@REPO@#$REPO#g" "$REPO/deployment/tracker-field.service" \
      | sudo tee /etc/systemd/system/$UNIT.service >/dev/null
    sudo systemctl daemon-reload
    sudo systemctl enable $UNIT
    echo "Installed. Starts on every boot while $REPO/field.env exists."
    echo "Start it now: bash scripts/field_autostart.sh start"
    ;;
  remove)
    sudo systemctl disable --now $UNIT 2>/dev/null || true
    sudo rm -f /etc/systemd/system/$UNIT.service
    sudo systemctl daemon-reload
    echo "Removed. The tracker only runs when you start it by hand."
    ;;
  start|stop|restart)
    sudo systemctl "$1" $UNIT
    systemctl --no-pager --lines=0 status $UNIT || true
    ;;
  status)
    systemctl --no-pager --lines=15 status $UNIT || true
    ;;
  log)
    journalctl -u $UNIT -f -n 50
    ;;
  hotspot-on)
    PSK="${2:?usage: hotspot-on PASSWORD [CHANNEL]  (password: 8+ characters)}"
    CH="${3:-149}"                # 36 failed on the Pi 5 in Nigeria (4 Dec); 149 works
    if iw reg get 2>/dev/null | grep -q "country 00"; then
      echo "Wi-Fi country is not set (5 GHz hotspots need it): sudo raspi-config > Localisation > WLAN Country"
      exit 1
    fi
    sudo nmcli con delete $AP >/dev/null 2>&1 || true
    sudo nmcli con add type wifi ifname wlan0 con-name $AP autoconnect yes ssid TrackerPi \
      802-11-wireless.mode ap 802-11-wireless.band a 802-11-wireless.channel "$CH" \
      ipv4.method shared ipv4.addresses 10.43.0.1/24 \
      wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PSK" >/dev/null
    sudo nmcli con modify $AP connection.autoconnect-priority 100
    sudo nmcli con up $AP
    echo "Hotspot 'TrackerPi' on 5 GHz channel $CH. Join it, then open http://10.43.0.1:8080"
    echo "While it is on, the Pi does not join your normal Wi-Fi (Ethernet still works)."
    ;;
  hotspot-off)
    sudo nmcli con down $AP 2>/dev/null || true
    sudo nmcli con modify $AP connection.autoconnect no 2>/dev/null || true
    echo "Hotspot off; the Pi joins your normal Wi-Fi again."
    ;;
  *)
    sed -n '2,12p' "$0"; exit 2 ;;
esac
