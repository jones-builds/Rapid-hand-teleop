# RAPID Hand — Bimanual Build, Control & Apple Vision Pro Teleoperation

Two 20-DOF **RAPID Hands** (40 DYNAMIXEL servos total) built from the open-source
[SYSU-RoboticsLab/RAPID-Hand](https://github.com/SYSU-RoboticsLab/RAPID-Hand) design, with a mirrored
left hand, custom calibration tooling, scripted dexterity demos, and real-time 50 Hz teleoperation
driven by **Apple Vision Pro** hand tracking.

Built at the **MARS Lab, Purdue University** (Fall 2026) by **Jones Soosai Rathinam** and **Abel Guillen**.

📄 **Project website:** [jones-builds.github.io/Rapid-hand-teleop](https://jones-builds.github.io/Rapid-hand-teleop/) (served from [`docs/`](docs/))

![Both RAPID Hands](media/build/14-both-hands.jpg)

## Videos

| Inside the Vision Pro | From the outside |
|---|---|
| [![Vision Pro POV](docs/assets/video/teleop-visionpro-main.jpg)](docs/assets/video/teleop-visionpro-main.mp4) | [![Outside view](docs/assets/video/teleop-outside-main.jpg)](docs/assets/video/teleop-outside-main.mp4) |

More clips: [both hands together](docs/assets/video/demo-bimanual-2.mp4) ·
[seated teleop](docs/assets/video/teleop-outside-2.mp4) ·
[bimanual demo](docs/assets/video/demo-bimanual.mp4) ·
[finger sequence](docs/assets/video/demo-right-hand-fingers.mp4) ·
[gestures](docs/assets/video/demo-right-hand-gestures.mp4) ·
[grasping a bar](docs/assets/video/demo-grasp-bar.mp4) ·
earlier sessions: [inside](docs/assets/video/teleop-visionpro-pov.mp4), [outside](docs/assets/video/teleop-outside-1.mp4) — or watch them all on the
[project website](https://jones-builds.github.io/Rapid-hand-teleop/#videos).

---

## Highlights

- **Two complete hands** — right hand from the upstream design, left hand made by mirroring and
  reprinting the parts (including a redesigned left palm).
- **40× DYNAMIXEL XL330-M288-T** on two independent buses: two U2D2 adapters, two U2D2 Power Hubs,
  two dedicated 5 V supplies. Protocol 2.0 at 4 Mbps, `GroupSyncWrite` for all joints in one packet.
- **Calibration pipeline** — torque-off manual posing to record OPEN/CLOSE encoder tables per motor,
  with Extended Position mode (Mode 4) for joints whose range crosses the 0/4095 tick boundary.
- **Mechanical iteration** — added bearings, reprinted modified gears and axles, improved inner wire
  routing, printed a calibration board and a hand stand.
- **Demos** — counting, sine-wave ripple, tip-pinch ladder, tripod pinch, finger gaiting, piano
  arpeggio, rock-paper-scissors, mirrored bimanual grasp and handover.
- **Vision Pro teleoperation** — `avp_stream` 25-joint skeleton → per-joint flexion angles →
  normalized curl ratios → clamped motor targets, EMA-smoothed at 50 Hz, for one or both hands.

## Repository layout

```
rapid-hand-teleop/
├── software/
│   ├── tools/          # motor scan, current/voltage check
│   ├── calibration/    # per-hand, per-finger OPEN/CLOSE calibration
│   ├── right_hand/     # right hand motion + demo scripts (IDs 0–19, COM9)
│   ├── left_hand/      # left hand motion + demo scripts (IDs 21–40, COM10)
│   ├── bimanual/       # synchronized two-hand demos
│   ├── teleop/         # Apple Vision Pro teleoperation (modular, uses hand_config.py)
│   │   └── standalone/ # latest single-file teleop scripts
│   └── archive/        # older versions kept for reference
├── hardware/
│   ├── cad/            # SolidWorks parts/assembly, STEP, STL
│   └── README.md       # bill of materials, wiring, motor ID map
├── media/build/        # build photos
├── docs/assets/video/  # teleop + demo videos (H.264, 720p)
├── reports/            # weekly lab reports (Sep–Nov 2026)
└── docs/               # project website (GitHub Pages)
```

See [`software/README.md`](software/README.md) for what every script does and
[`hardware/README.md`](hardware/README.md) for the electronics and wiring.

## Quick start

```bash
python -m venv .venv
# Windows
.venv\Scripts\activate
pip install -r requirements.txt

# 1. Check every motor answers on the bus
python software/tools/scan_motors.py

# 2. Run a demo (edit PREFERRED_PORT at the top if your COM port differs)
python software/right_hand/right_hand_demos.py
python software/bimanual/bimanual_demos.py

# 3. Teleoperation: open Tracking Streamer on the Vision Pro, press Start, then
python software/teleop/test_avp_stream.py        # confirm data arrives (set YOUR_AVP_IP first)
python software/teleop/avp_left_hand_teleop.py   # one hand
python software/teleop/avp_bimanual_teleop.py    # both hands (USE_MOCK_SIMULATOR=True to test offline)
```

> ⚠️ Always run with a current-limited supply the first time, keep a hand on the power switch,
> and re-run calibration after any mechanical change — the OPEN/CLOSE tables are hardware-specific.

## Teleoperation pipeline

```
Vision Pro (Tracking Streamer app) ──gRPC/Wi-Fi──► avp_stream (25×4×4 joint poses)
   → joint_angle_deg() per MCP/PIP/DIP           (angle between bone vectors)
   → extract_finger_ratios()                     (angle → 0..1 curl, per-finger ranges)
   → ratios_to_motor_targets()                   (lerp OPEN→CLOSE ticks, clamped to calibrated range)
   → EMA filter (α = 0.35)                       (removes tracking jitter)
   → GroupSyncWrite @ 50 Hz on COM9 + COM10      (one packet per hand per frame)
```

**Troubleshooting:** if the stream initializes but no data arrives, run
`Test-NetConnection <avp_ip> -Port 12345` in PowerShell. Ping OK but TCP fails means Tracking
Streamer is not listening — force-quit it on the headset, reopen, press Start.

## Credits

- Mechanical design: [RAPID-Hand](https://github.com/SYSU-RoboticsLab/RAPID-Hand) by SYSU Robotics Lab
  (see that repository for its own license on the original CAD).
- Vision Pro streaming: [`avp_stream` / VisionProTeleop](https://github.com/Improbable-AI/VisionProTeleop).
- Motor SDK: [ROBOTIS DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK).
- Build, mirroring, calibration, control and teleop code: Jones Soosai Rathinam & Abel Guillen, MARS Lab, Purdue.

## License

The code in `software/` is released under the **MIT License** (see [`LICENSE`](LICENSE)). In plain
terms: anyone may use, copy or modify the code, including in their own projects, as long as they keep
the copyright notice crediting the authors. It comes with no warranty. The CAD files that come from the
original RAPID-Hand project follow that project's own license.
