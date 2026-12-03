# Linker-Hand

## Project 3: Dexterous Hand Controls Software Development

### Project Requirements

- Develop a real-time dexterous hand control system using vibe coding.
- Use camera/video input to recognize human hand gestures or hand poses.
- Learn to use the CAN protocol to communicate with the robotic hand and send motor/joint commands.
- Map human hand motion to the robotic dexterous hand for real-time tracking.
- Build a simple interface to visualize the video, detected hand pose, CAN communication status, and robot response.

### Bonus Ideas

- Continuous joint-angle retargeting
- Gesture recording and replay
- Low-pass filtering / smoothing
- Web-based control dashboard

### Recommended Resources

- OpenCV — webcam/video processing and visualization
- LinkerHand Python SDK

<https://cdn.robotshop.com/rbm/790bbab7-d10c-4803-a563-eb90579ac7e8/a/a1167c60-d6a7-40ac-a059-6eef37ef7352/ae9c5b1e_l10-product-manual.pdf>

### Team Assignments

- Part 1: CAN communication: Gabrielle
- Part 2: Software design - Shutong Zhong
- Part 3: Computer vision - hand recognition: Rosa
- Part 4: Hand control Sichen

### Demo of what we want to do

Zoom call 5 min

## Software

The control GUI (manual joint control, 3D URDF view, camera hand tracking, CAN link monitor; Linux and macOS) is in [`software/`](software/). See [`software/README.md`](software/README.md) to install and run it, and [`software/docs/macOS.md`](software/docs/macOS.md) for macOS.

Clone with submodules (official SDK and URDF):

```bash
git clone --recurse-submodules https://github.com/rosasilvah/Linker-Hand.git
```
