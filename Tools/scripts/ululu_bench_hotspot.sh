#!/usr/bin/env bash
# Start (or restart) the drone bench hotspot on wlo1 with a shared IPv4 subnet.
#
# The flight controller's SERIAL6 is the SeekFree SPI WiFi module, configured as
# a client: it joins this SSID and reports to WIFI_IP0..3:WIFI_PORT. Point the
# vehicle at this network once with Tools/scripts/ululu_wifi_params.py over USB:
#
#   uv run --with pymavlink python Tools/scripts/ululu_wifi_params.py \
#       /dev/ttyACM0 drone-bench benchdrone123
#
# Usage: pkexec Tools/scripts/ululu_bench_hotspot.sh [ssid] [password]
set -euo pipefail

SSID="${1:-drone-bench}"
PASS="${2:-benchdrone123}"
CON=drone-bench-ap
IFACE=wlo1

nmcli radio wifi on
nmcli con delete "$CON" >/dev/null 2>&1 || true
nmcli con add type wifi ifname "$IFACE" con-name "$CON" autoconnect no ssid "$SSID"
nmcli con modify "$CON" 802-11-wireless.mode ap 802-11-wireless.band bg \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled
nmcli con up "$CON"

echo "hotspot '$SSID' up on $IFACE"
ip -br addr show "$IFACE"
echo "ground station listens on udp 14550; vehicle heartbeats appear in ip neigh as 10.42.0.x"
