#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
usb=
for f in /sys/bus/usb/devices/*/serial; do
  if [[ $(cat "$f" 2>/dev/null) == 210248AC9116 ]]; then usb=${f%/serial}; break; fi
done
[[ -n "$usb" && $(cat "$usb/idVendor") == 0403 && $(cat "$usb/idProduct") == 6014 ]]
printf -v node '/dev/bus/usb/%03d/%03d' "$(cat "$usb/busnum")" "$(cat "$usb/devnum")"
args=(--rm --network none --read-only --cap-drop ALL --security-opt no-new-privileges --device="$node" -v "$PWD:/bringup:ro")
img=vllm/vllm-openai:v0.31.0
if [[ -L "$usb:1.0/driver" ]]; then
  trap 'if [[ ! -L "$usb:1.0/driver" ]]; then timeout 8 docker run "${args[@]}" --entrypoint /bringup/tools/reattach-ftdi "$img" "$node"; fi' EXIT
fi
jtimeout=${2:-300}
timeout "$jtimeout" docker run "${args[@]}" -e LD_LIBRARY_PATH=/bringup/tools/root/usr/lib/aarch64-linux-gnu --entrypoint /bringup/tools/root/usr/bin/openocd "$img" -f "/bringup/src/$1"
