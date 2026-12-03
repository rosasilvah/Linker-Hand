# macOS setup and usage

Running the LinkerHand control console on macOS (Apple Silicon / Intel). Tested on macOS 26 · M-series · Python 3.12 · CANable2 (slcan firmware) + LinkerHand L6 left hand: connection, status readback, speed/torque sending, 3D view and built-in-camera hand tracking all work.

---

## 1. Differences from Linux

| | Linux | macOS |
|---|---|---|
| CAN interface | SocketCAN `can0` (`slcand` + `ip link`, requires sudo) | **No SocketCAN**: python-can's `slcan` interface opens the adapter serial port `/dev/cu.usbmodem*` directly |
| Driver / permissions | `tools/can0_restart.sh`, sudoers | **No driver, no sudo** (uses the built-in USB CDC serial driver) |
| Link statistics | `/sys/class/net/can0/statistics` | Software counters (TX/RX frame counts, send errors) |
| Camera | Local or Windows stream | **Built-in camera** by default (video source `0`, AVFoundation) |
| Launch | `tools/start_linkerhand_gui.sh` | **`LinkerHand Control.app`** (Launchpad / Spotlight), or the command line |

Where it is implemented (the official SDK submodule is not modified):

- `can_port.py`: finds the USB-CAN serial port and opens the bus with `slcan`
- `l6_patch.py`: on non-Linux systems replaces the SDK's `init_can_bus` / `send_frame` and adds `bus_stats()`
- `gui_control.py`: uses software link statistics on non-Linux; closes the serial port on exit; platform-specific hint messages

---

## 2. One-time installation

### 2.1 Python 3.10–3.12

The system `/usr/bin/python3` is 3.9, which is too old (not supported by MediaPipe / newer dependencies). Install 3.12 using either:

```bash
brew install python@3.12          # Homebrew
# or
uv python install 3.12            # uv
```

### 2.2 Clone and install

```bash
git clone --recurse-submodules https://github.com/rosasilvah/Linker-Hand.git
cd Linker-Hand/software
bash tools/setup_macos.sh
```

`setup_macos.sh` does the following:

1. Finds Python 3.10–3.12. You can also specify one with `LINKERHAND_PYTHON=/path/to/python3.12`.
2. Runs `git submodule update --init --recursive` if the submodule is missing.
3. Creates `.venv/` and installs dependencies: PyQt5, python-can, pyserial, PyYAML, numpy, pyqtgraph, PyOpenGL, opencv-python-headless, mediapipe.
4. Builds `~/Applications/LinkerHand Control.app`.

Optional flags:

- `--no-tracking`: do not install OpenCV / MediaPipe.
- `--no-app`: do not build the .app.

> As on Linux, install only **`opencv-python-headless`**, not `opencv-python`; otherwise its bundled Qt conflicts with PyQt5.

### 2.3 Manual installation (without the script)

```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
bash tools/make_macos_app.sh      # optional: build the .app
```

---

## 3. Connecting the hardware

1. Wiring is the same as on Linux: 24 V to the large XT30 pins, CAN-H / CAN-L to the small pins. For a single hand enable the adapter's 120 Ω termination; with power off, CAN-H↔CAN-L should measure 60 Ω.
2. Power-up order: **apply 24 V to the hand first → plug in the USB-CAN adapter → open the App**.
3. Confirm the system has detected the adapter:

```bash
ls /dev/cu.usbmodem*
# e.g. /dev/cu.usbmodem207B325D594B1

ioreg -p IOUSB | grep -i canable
# e.g. CANable2 b158aa7 github.com/normaldotcom/canable2.git
```

Meaning of `can:` in `hand_config.yaml` on macOS:

| Value | Meaning |
|---|---|
| `can0` (default) / `auto` / empty | Auto-detect the adapter serial port (prefers VID:PID `16d0:117e` CANable2) |
| `/dev/cu.usbmodemXXXX` | Use a specific serial port (when several adapters are connected) |
| `slcan:/dev/cu.usbmodemXXXX` | Same as above, explicit form |

The same `hand_config.yaml` can be shared between Linux and macOS. On Linux, `can0` still means the SocketCAN interface.

### 3.1 Quick command-line self-test (optional)

Without opening the GUI, send `0x09` (request all status) to the left hand (`0x28`) and see whether it replies:

```bash
.venv/bin/python - <<'EOF'
import can, time
bus = can.Bus(interface="slcan", channel="/dev/cu.usbmodem207B325D594B1", bitrate=1000000)  # change to your serial port
bus.send(can.Message(arbitration_id=0x28, data=[0x09], is_extended_id=False))
t = time.time()
while time.time() - t < 0.5:
    m = bus.recv(0.1)
    if m:
        print(hex(m.arbitration_id), bytes(m.data).hex())
bus.shutdown()
EOF
```

Expected output looks like this (the frame starting with `01` holds the 6 joint positions):

```
0x28 01ffcdfffdfbff
0x28 020000000000
0x28 030000
```

It is normal for the `02`/`03` frames to be all zeros: the speed and torque limits reset to zero after the hand loses power. The GUI sends them again automatically at startup. For the right hand, replace `0x28` with `0x27`.

---

## 4. Launching

**App**: search for "LinkerHand Control" in Launchpad / Spotlight, or open `~/Applications/LinkerHand Control.app` in Finder.

**Command line**:

```bash
.venv/bin/python gui_control.py               # real hardware
.venv/bin/python gui_control.py --demo        # no hardware: simulated hand
open -a "LinkerHand Control" --args --demo    # start demo mode via the App
```

- The App's output log is at `~/Library/Logs/LinkerHandControl.log`.
- The App is only a launcher that runs the code and `.venv` in the repository, so it does not need to be rebuilt after `git pull`. **If you move the repository**, rerun `bash tools/make_macos_app.sh`.
- The first time you open it from Finder, if macOS says the developer cannot be verified: right-click the App → Open → Open.

The App also opens **without the USB-CAN adapter**: it then runs on the simulated hand (top bar: "no hardware (simulated)") and shows a **Connect hardware** button. Plug in the adapter, power the hand, and click it; the App relaunches and connects to the real hand.

> **The hand moves at startup**: the GUI automatically sends speed/torque and moves the hand to the initial position `[250]*6` (mostly open). Make sure nothing is around the hand before opening it.

---

## 5. Hand tracking (built-in camera)

1. Switch to **Hand tracking** in the top bar. The video source defaults to `0`, i.e. the built-in camera; for an external camera enter `1`, `2`, …
2. Click **Connect**. On first use macOS asks for camera permission; click "Allow".
3. With the palm open click **Record "open"**, with a fist click **Record "fist"**, then check **Drive the robot hand**.

If no prompt appears and the video does not open: go to **System Settings → Privacy & Security → Camera**, allow **LinkerHand Control** (when launched from the command line, allow **Terminal / iTerm / VS Code** instead), then reconnect.

You can still enter a Windows stream address `http://<IP>:8080/video` as the video source (see `win_cam_server.py`).

---

## 6. Troubleshooting

| Symptom | Fix |
|---|---|
| Top bar shows "no hardware (simulated)" / the log says "No USB-CAN adapter found" | The App could not open the adapter and fell back to the simulated hand. If `ls /dev/cu.usbmodem*` prints nothing, replug the adapter or try another cable/port (some USB-C adapters/docks are unreliable) |
| "Could not open slcan … Resource busy" | The serial port is in use: another GUI or test script is still open. Check with `pgrep -fl gui_control.py` and close it |
| Link in the top bar stays offline / RX is 0 | Check the 24 V supply, the small XT30 pins and the 60 Ω termination; run the self-test script from 3.1; make sure `hand_type` matches the hand's side (left `0x28` / right `0x27`) |
| Positions can be read but the hand does not move | Speed/torque are 0 (reset after power loss): click Send under "Speed / torque limit", or restart the App |
| Hand stops responding mid-run | Close the App first → replug the USB-CAN adapter → reopen. Do not unplug the hand or cut its power while the App is running |
| Log says "Hardware version number not recognized" | This L6 firmware does not answer version queries (same on Linux); safe to ignore |
| Tracking page shows "Cannot open local camera 0" | Camera permission not granted (see section 5), or another program (Zoom, FaceTime) is using the camera |
| Double-clicking the App does nothing | Check `~/Library/Logs/LinkerHandControl.log`; if `.venv` does not exist, rerun `bash tools/setup_macos.sh` |
| Font warning `missing font family "SF Pro Text"` | Harmless Qt message; can be ignored |
