#!/usr/bin/env bash
# Rebuild the slcan can0 (to recover a CANable2/RH02 PRO from bus-off, or for initial setup after boot).
# Usage: sudo bash can0_restart.sh [/dev/ttyACM0]
# Passwordless: run tools/install_can0_sudoers.sh (or add this line manually via sudo visudo, replacing <user> with your username):
#   <user> ALL=(root) NOPASSWD: /usr/bin/pkill slcand, /usr/bin/slcand, /usr/sbin/ip link set can0 up, /usr/sbin/ip link set can0 down
set -u
# Auto-locate the CANable2 serial port (/dev/serial/by-id/*CANable*); can also be passed as an argument
DEV="${1:-}"
if [ -z "$DEV" ]; then
  DEV=$(ls /dev/serial/by-id/*[Cc][Aa][Nn]able* 2>/dev/null | head -1)
  [ -n "$DEV" ] && DEV=$(readlink -f "$DEV")
fi
[ -z "$DEV" ] && DEV=$(ls -t /dev/ttyACM* 2>/dev/null | head -1)
echo "Using serial port: $DEV"
if [ "$(id -u)" -ne 0 ]; then
  echo "Root required: sudo bash $0 $DEV"; exit 1
fi
pkill slcand 2>/dev/null && sleep 0.5
if [ ! -e "$DEV" ]; then
  echo "$DEV not found. Check that the USB-CAN adapter is plugged in (lsusb should list 16d0:117e)"; exit 2
fi
slcand -o -s8 "$DEV" can0 || { echo "slcand failed to start (if it reports write: Input/output error, replug the USB-CAN adapter and retry)"; exit 3; }
sleep 0.5
ip link set can0 up || exit 4
ip -br link show can0
# Quick self-test: send 0x09 to the left hand 0x28; a 028 [7] 01 ... reply should appear within 1 s
if command -v candump >/dev/null; then
  timeout 1 candump can0 2>/dev/null | grep -v "\[1\]  09" &
  sleep 0.2; cansend can0 028#09; wait
fi
