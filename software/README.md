# LinkerHand Control GUI

A desktop control console for the **LinkerHand L6** dexterous hand: manual joint control, URDF-driven 3D pose visualization, and camera-based hand-tracking teleoperation.

Rewritten on top of the official [`linkerhand-python-sdk`](https://github.com/linker-bot/linkerhand-python-sdk) **without modifying the official SDK**: all device-side firmware differences are handled by the runtime patch `l6_patch.py`, and the SDK is included unchanged as a git submodule.

![Manual control page (running on the simulated hand)](docs/screenshot.png)

---

## Features

**Manual control page**

- Per joint: target slider + spin box + actual-position bar + tracking error Δ
- 3D model (official URDF + STL forward kinematics): solid = reported actual pose, translucent = target pose
- Grouped preset gestures, loop playback, pose recording/playback, direct sending of a target array
- Live status table, raw CAN frame monitor, link statistics (RX/TX frame rate, errors, response latency), log

**Hand tracking page**

- Camera view (local camera by default; an MJPEG stream from a Windows PC also works) + 21-keypoint overlay
- Switchable detection backend: **MediaPipe** (fast, includes 3D) / **RTMPose** (less noise) / **YOLO-pose** (requires your own 21-keypoint hand weights)
- Two-point calibration (record "open" and "fist"), features → 0–255 joint values
- Median + One-Euro filtering, output deadband / rate limit / direction consistency to suppress jitter
- One click to stream tracking results to the robot hand in real time

**Evaluation tab** (right-hand monitor panel)

- **Start recording / Stop & analyse**: logs commanded target, measured position and, while hand tracking drives the hand, the tracked values and tracker σ. While recording, the hand is sampled at 40 Hz in a background thread (still under the 50 Hz limit above; the screen keeps its normal refresh), and each sample is stamped with the arrival time of its position frame
- **Step test**: records while every joint goes open → half → open three times (1.2 s per pose) for a clean latency number; other controls are locked while it runs, **Stop all** aborts it
- Per joint: RMS and max **following error** (counts; includes the transient after each step), **response lag** (delay that best aligns measured with commanded, includes travel time) and **motion onset** (command → joint starts moving, timed for steps from rest)
- Each session is saved to `recordings/eval_<time>.csv` + `.json`; re-analyse offline with `python3 eval_recorder.py recordings/<file>.csv`

**General**

- **`--demo` hardware-free demo mode**: runs fully without a hand or CAN adapter. The simulated hand in `demo_api.py` is modeled on measured behavior of the real hand (command → motion start ≈ 70 ms, speed limit saturates at ≥175, does not move if speed/torque are zero after a power cycle), and the top bar shows "simulated hand (demo)"
- **Opens without hardware**: if the adapter is unplugged (or the port is busy / `can0` is down), the GUI does not quit; it opens on the simulated hand and the top bar shows **Connect hardware**. Plug in the adapter, power the hand and click it to reconnect

---

## Hardware and protocol notes (measured)

| Item | Notes |
|---|---|
| Hand | LinkerHand **L6**, 6 active DOF + 5 passive (linkage-driven, `mimic` in the URDF, **not independently controllable**) |
| Bus | Classic CAN 2.0 **@1 Mbps**, left hand ID `0x28` / right hand `0x27`; XT30(2+2): large pins 24 V/GND, small pins CAN-H/CAN-L |
| Position | Frame `0x01` + 6 bytes, `255` = open, `0` = fully flexed |
| Status | Some firmware **does not respond** to empty `0x01`/`0x64`/`0xC0` queries, only to `0x09` (request all) → handled by `l6_patch.py` |
| Speed/torque | **Reset to 0 every time the hand loses power; no joint moves until they are sent again**; some firmware only accepts **5+2 split-frame** writes (`0x05`×5 + `0x06`×2, `0x02`×5 + `0x03`×2) → supported in the patch |
| Timing | Command → motion start ≈ **70 ms**; speed limit saturates at ≥175 (full stroke ≈ 0.28 s); zero jitter while holding still |
| Caution | Keep the status query rate **≤ 50 Hz**; polling at ~1 kHz makes the hand stop completely |

No PID/gain interface; no voltage/battery telemetry.

---

## Installation

```bash
git clone --recurse-submodules https://github.com/rosasilvah/Linker-Hand.git
cd Linker-Hand/software
pip install -r requirements.txt
```

If you have already cloned it: `git submodule update --init --recursive`

Dependencies:

- **Required**: `PyQt5`, `python-can`, `PyYAML`, `numpy`, `pyqtgraph` + `PyOpenGL` (3D view)
- **Hand tracking**: `opencv-python-headless`, `mediapipe`
  > Do not install `opencv-python` / `opencv-contrib-python`: their bundled Qt plugins conflict with PyQt5 and cause an `xcb` crash at startup.
- **RTMPose backend (optional)**: `rtmlib`, `onnxruntime` (`onnxruntime-gpu` for GPU)
- **YOLO backend (optional)**: `ultralytics` + your own 21-keypoint hand `.pt` weights (Ultralytics has no official pretrained hand model)

---

## macOS

macOS has no SocketCAN: this project instead uses python-can's `slcan` interface to open the CANable2 serial port `/dev/cu.usbmodem*` directly, **no driver and no sudo required**. It also provides a **`LinkerHand Control.app`** that can be opened from Launchpad; hand tracking uses the built-in camera by default.

```bash
bash tools/setup_macos.sh      # create .venv, install dependencies, build ~/Applications/LinkerHand Control.app
```

See **[docs/macOS.md](docs/macOS.md)** for full steps and troubleshooting.

---

## Connecting the hardware

Linux: any SocketCAN interface is supported (for macOS see the previous section). With a **CANable2 / Jhoinrch RH02 PRO** (slcan firmware, shows up as `/dev/ttyACM*`):

```bash
sudo bash tools/can0_restart.sh          # find serial port by-id → slcand → can0 up → self-test reply
sudo bash tools/install_can0_sudoers.sh  # optional: run the command above without a password from now on
```

Wiring: 24 V to the large XT30 pins, CAN-H/CAN-L to the small pins; for a single hand enable the adapter's 120 Ω termination. **With power off, CAN-H↔CAN-L measured at the adapter should read 60 Ω** (120 Ω = the cable does not reach the hand).

> **Close the GUI first** before unplugging the hand or cutting its power, otherwise the adapter goes bus-off (the CANable2 does not recover automatically) and you need to rerun `can0_restart.sh`.

---

## Usage

```bash
bash tools/start_linkerhand_gui.sh   # detect adapter → rebuild can0 if needed → start GUI
# or directly: python3 gui_control.py
python3 gui_control.py --demo        # no hand / no adapter: simulated-hand demo mode (teaching, screenshots, UI development)
```

Configuration is in [`hand_config.yaml`](hand_config.yaml): left/right hand, model, CAN interface, startup speed/torque, camera address, tracking backend and filter parameters.

### Evaluation

Open the **Evaluation** tab on the manual page. Run **Step test** for the hand's command → motion-start latency, or press **Start recording**, then drive the hand (sliders, presets, or hand tracking), then **Stop & analyse**. In `--demo` the step test reports a motion onset of ≈ 70 ms, the latency built into the simulated hand. That is a sanity check of the code only: the simulated hand moves exactly as the estimator assumes, so the number that matters is the one measured on the real hand.

Onset times use the exact send time of each command and the arrival time of each position frame; the start of motion is placed between the two samples around it (25 ms apart) using the joint's travel rate. Steps taken while a joint is still moving, or across a gap in the hand's replies, are not timed. Tests: `python3 -m unittest discover tests`.

### Hand tracking

The local camera (video source `0`) is used by default; just click "Connect". If this machine has no camera, you can stream from another **Windows** PC:

```powershell
pip install opencv-python
python win_cam_server.py            # prints http://<local IP>:8080/video
```

Then switch to "Hand tracking" at the top of the GUI → enter that address → Connect → with the palm open click **Record "open"**, with a fist click **Record "fist"** → check "Drive the robot hand".

Tuning: too much jitter → switch to the RTMPose backend, increase deadband/smoothing; too much latency → reduce smoothing, increase the maximum step change. The UI shows jitter σ and inference time.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `can0` does not exist but `slcand` is running | The adapter re-enumerated and the serial port changed (`ttyACM1`→`ttyACM0`); rerun `tools/can0_restart.sh` |
| Hand sends no frames at all | Check whether `/sys/class/net/can0/statistics/rx_packets` increases (`candump` echoes frames sent by this machine, which is easy to misread); no increase → check 24 V, measure 60 Ω, inspect the small XT30 pins |
| Hand does not move but positions can be read | Speed/torque are 0 (reset after power loss); click "Send" or restart the GUI (it sends them automatically) |
| `xcb` plugin crash at startup | Uninstall `opencv-python` / `opencv-contrib-python` and install `opencv-python-headless` instead |
| Low-level debugging needed | `sudo pkill slcand` to release the serial port, then use `tools/linkerhand_slcan_*.py` (talks to the slcan serial port directly, no root needed) |

`tools/` also contains: step/hold response measurement (`linkerhand_step_test.py`, `linkerhand_hold_test.py`), baud-rate scanning, ACK detection, and a tkinter fallback GUI that does not depend on SocketCAN, `tk_fallback_gui.py`.

---

## License

The code in this repository is licensed under [MIT](LICENSE). The official SDK and URDF under `third_party/` belong to their respective upstream repositories and follow their original licenses.
