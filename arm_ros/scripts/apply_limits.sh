#!/bin/bash
# Run after editing arm_limits.yaml:  ./scripts/apply_limits.sh
#  1. regenerates the firmware limits header
#  2. fills in this PC's LAN IP as the micro-ROS agent address
#  3. rebuilds the firmware and (if the ESP32 answers on Wi-Fi) sends it over the air
set -e
cd "$(dirname "$0")/.."
IP=$(ip -4 route get 1.1.1.1 2>/dev/null | grep -oP 'src \K[0-9.]+' | head -1)
[ -n "$IP" ] && sed -i "s|^agent: {ip: .*|agent: {ip: \"$IP\", port: 8888}   # ip is filled in by scripts/apply_limits.sh|" arm_limits.yaml
python3 scripts/gen_config.py
cd firmware
env -u ROS_DISTRO -u AMENT_PREFIX_PATH /root/.platformio/penv/bin/pio run
ESP=${1:-arm.local}
if ping -c1 -W1 "$ESP" >/dev/null 2>&1; then
  env -u ROS_DISTRO -u AMENT_PREFIX_PATH /root/.platformio/penv/bin/pio run -t upload --upload-port "$ESP"
else
  echo "ESP32 not reachable at $ESP: firmware built. Flash by USB (scripts/flash_usb.ps1 on Windows) or pass the ESP32 IP:  ./scripts/apply_limits.sh <ip>"
fi
