#!/usr/bin/env bash
# macOS one-time setup: Python venv (.venv) + dependencies + submodules + "LinkerHand Control.app"
# Usage: bash tools/setup_macos.sh [--no-tracking] [--no-app]
#   --no-tracking  skip OpenCV / MediaPipe (hand tracking page)
#   --no-app       do not build the .app (run with: .venv/bin/python gui_control.py)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
TRACKING=1; APP=1
for a in "$@"; do
  case "$a" in --no-tracking) TRACKING=0 ;; --no-app) APP=0 ;; esac
done

[ "$(uname)" = "Darwin" ] || { echo "This script is for macOS."; exit 1; }

# 1) Python 3.10–3.12 (MediaPipe / PyQt5 wheels); macOS system python 3.9 is too old
PY="${LINKERHAND_PYTHON:-}"
if [ -z "$PY" ]; then
  for c in python3.12 python3.11 python3.10 "$HOME/.local/bin/python3.12" /opt/homebrew/bin/python3.12 /opt/homebrew/bin/python3.11; do
    if command -v "$c" >/dev/null 2>&1; then PY="$(command -v "$c")"; break; fi
  done
fi
if [ -z "$PY" ]; then
  echo "❌ Python 3.10–3.12 not found. Install one, e.g.:  brew install python@3.12   or   uv python install 3.12"
  echo "   then rerun, or point LINKERHAND_PYTHON at it."
  exit 1
fi
echo "▶ Python: $PY ($("$PY" --version))"

# 2) Submodules (official SDK + URDF)
if git -C "$REPO" rev-parse --git-dir >/dev/null 2>&1 && [ ! -f "$REPO/third_party/linkerhand-python-sdk/LinkerHand/linker_hand_api.py" ]; then
  echo "▶ git submodule update --init --recursive"
  git -C "$REPO" submodule update --init --recursive
fi

# 3) venv + dependencies
if [ ! -x "$REPO/.venv/bin/python" ]; then
  echo "▶ Creating $REPO/.venv"
  "$PY" -m venv "$REPO/.venv"
fi
VPY="$REPO/.venv/bin/python"
"$VPY" -m pip install -q --upgrade pip
"$VPY" -m pip install -q "PyQt5>=5.15" "python-can>=4.0" "pyserial>=3.5" "PyYAML>=6.0" "numpy>=1.24" "pyqtgraph>=0.13" "PyOpenGL>=3.1"
if [ "$TRACKING" = 1 ]; then
  echo "▶ Installing hand-tracking deps (opencv-python-headless, mediapipe)"
  "$VPY" -m pip install -q "opencv-python-headless>=4.8" "mediapipe>=0.10"
fi
"$VPY" -c "import PyQt5, can, serial, yaml, numpy, pyqtgraph; print('✔ core deps OK')"

# 4) .app
if [ "$APP" = 1 ]; then
  bash "$HERE/make_macos_app.sh"
fi

# 5) Adapter check (informational)
if ls /dev/cu.usbmodem* >/dev/null 2>&1; then
  echo "✔ USB-CAN adapter port: $(ls /dev/cu.usbmodem* | head -1)"
else
  echo "ℹ No /dev/cu.usbmodem* yet: plug in the CANable2 adapter before starting the GUI (or use --demo)."
fi
echo "Done."
