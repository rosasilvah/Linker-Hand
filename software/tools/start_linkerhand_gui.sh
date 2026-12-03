#!/usr/bin/env bash
# One-step launcher for the LinkerHand control console (code/linkerhand_gui, refactored from the official GUI):
#   1) find the CANable2/RH02 PRO serial port  2) rebuild slcan can0 (needs sudo; can be made passwordless)  3) start the GUI
# Usage: bash start_linkerhand_gui.sh [--demo]
#   --demo  hardware-free demo mode (simulated hand, see demo_api.py): skips adapter and can0 checks
#   all other arguments are passed through to gui_control.py
# Recommended power-up order: 24V to the hand first → plug in USB-CAN → run this script. Close the GUI before unplugging the hand or cutting its power.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# GUI directory: standalone repo = repo root; monorepo = ../linkerhand_gui
if [ -f "$HERE/../gui_control.py" ]; then GUI_DIR="$HERE/.."; else GUI_DIR="$HERE/../linkerhand_gui"; fi
DEMO=0; for a in "$@"; do [ "$a" = "--demo" ] && DEMO=1; done

# macOS: no SocketCAN/slcand; the GUI opens /dev/cu.usbmodem* directly via slcan (see docs/macOS.md)
if [ "$(uname)" = "Darwin" ]; then
  if [ "$DEMO" = 0 ] && ! ls /dev/cu.usbmodem* >/dev/null 2>&1; then
    echo "❌ No USB-CAN adapter (/dev/cu.usbmodem*). Plug it in and retry, or use --demo."; exit 1
  fi
  cd "$GUI_DIR" || exit 3
  export PYTHONDONTWRITEBYTECODE=1
  PY="${LINKERHAND_PYTHON:-$GUI_DIR/.venv/bin/python}"; [ -x "$PY" ] || PY=python3
  exec "$PY" gui_control.py "$@"
fi

if [ "$DEMO" = 1 ]; then
  echo "▶ Demo mode: skipping hardware checks, using the simulated hand (--demo)"
else
  # 1) adapter
  if ! lsusb | grep -q "16d0:117e"; then
    echo "❌ No USB-CAN adapter detected (16d0:117e CANable2). Plug it in and retry, or use --demo without hardware."; exit 1
  fi

  # 2) can0: skip the rebuild if it is already UP and the hand replies
  need_restart=1
  if ip -br link show can0 2>/dev/null | grep -q " UP "; then
    TMP=$(mktemp)
    timeout 1 candump can0 > "$TMP" 2>/dev/null &
    sleep 0.2; cansend can0 028#09 2>/dev/null; wait
    if grep -q "028   \[7\]  01" "$TMP"; then need_restart=0; echo "✔ can0 is up and the hand replies"; fi
    rm -f "$TMP"
  fi
  if [ "$need_restart" = 1 ]; then
    echo "▶ Rebuilding can0 …"
    if [ -x /usr/local/sbin/linkerhand-can0-restart ]; then
      sudo -n /usr/local/sbin/linkerhand-can0-restart || sudo /usr/local/sbin/linkerhand-can0-restart || { echo "❌ Failed to bring up can0"; exit 2; }
    else
      sudo bash "$HERE/can0_restart.sh" || { echo "❌ Failed to bring up can0"; exit 2; }
    fi
  fi

  # 3) if the GUI is already running, just say so (demo mode may run alongside the real-hardware GUI)
  if pgrep -f "linkerhand_gui/gui_control.py" >/dev/null; then
    echo "ℹ GUI is already running; not starting another"; exit 0
  fi
fi

cd "$GUI_DIR" || exit 3
echo "▶ Starting GUI …"
export PYTHONDONTWRITEBYTECODE=1
PY="${LINKERHAND_PYTHON:-$HOME/miniconda3/bin/python3}"; [ -x "$PY" ] || PY=python3
exec "$PY" gui_control.py "$@"
