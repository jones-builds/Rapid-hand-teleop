# Software

All scripts talk to the motors directly through the ROBOTIS DynamixelSDK (Protocol 2.0, 4 Mbps).
Most scripts auto-detect the COM port and fall back to a menu if `PREFERRED_PORT` is not found.

| Hand  | Port (default) | Motor IDs | Extended Position (Mode 4) IDs |
|-------|----------------|-----------|--------------------------------|
| Right | `COM9`         | 0–19      | 0, 3, 7, 13, 15, 16            |
| Left  | `COM10`        | 21–40     | 25, 30, 34, 37, 39             |

Finger → motor map (4 motors per finger: MCP-A, MCP-B, PIP, DIP):

| Finger | Right IDs   | Left IDs    |
|--------|-------------|-------------|
| Index  | 0, 1, 2, 3  | 21–24       |
| Middle | 4–7         | 25–28       |
| Ring   | 8–11        | 29–32       |
| Pinky  | 12–15       | 33–36       |
| Thumb  | 16–19       | 37–40       |

## tools/
| File | What it does | Original name |
|------|--------------|---------------|
| `scan_motors.py` | Pings IDs 0–19 and reports which motors respond | `rapid_hand_controller.py` |
| `current_check.py` | Sends a pose and samples present current (mA) and bus voltage per motor, for either hand | `currentcheck.py` |

## calibration/
Torque is disabled so you can pose fingers by hand; the script records encoder ticks at each prompt.

| File | What it does | Original name |
|------|--------------|---------------|
| `right_hand_calibration.py` | Guided 4-step per-finger + thumb calibration for the right hand | `righthand_calib.py` |
| `right_neutral_calibration.py` | Reads neutral positions and checks which motors need Mode 4 | `rightcalib.py` |
| `right_grasp_calibration.py` | Records all 20 right-hand positions in a manually posed grasp | `graspcali_right.py` |
| `left_hand_calibration.py` | Neutral/limit capture and Mode 4 check for the left hand | `left_calibration.py` |
| `left_thumb_calibration.py` | Thumb-only (IDs 37–40) signed 32-bit position capture | `thumnb_leftcali.py` |
| `ring_calibration.py` | Ring finger capture, right (8–11) or left (29–32) | `ringclaibrateright.py` |

## right_hand/
| File | What it does | Original name |
|------|--------------|---------------|
| `right_finger_sequence.py` | Homes the hand, moves each finger and the thumb in sequence, closes/opens all | `righthand.py` |
| `right_grasp.py` | Close-and-hold full grasp, then open together | `rightgrasp.py` |
| `right_hand_demos.py` | **Latest.** Individual fingers, tip-pinch ladder, full grasp, count 1–5, sine-wave ripple, gesture combo, starburst finale | `righthand_1.py` |

## left_hand/
| File | What it does | Original name |
|------|--------------|---------------|
| `left_finger_sequence.py` | Finger/thumb sequence with differential side-lean compensation on the index MCP (21 & 22) | `lefthand.py` |
| `left_full_close.py` | Open → close-and-hold → open all fingers together | `LEFTHANDFULLCLSOE.py` |
| `left_gestures.py` | Individual fingers, full grasp, tripod pinch, finger wave, thumbs-up, peace sign, rock + OK | `legt_new.py` |
| `left_demos_v2.py` | Count 1–5, sine-wave ripple, finger gaiting, lateral key pinch, web-shooter, starburst | `left_new2.py` |
| `left_demos_v3.py` | **Latest.** Pinch ladder, index flick, piano arpeggio + trill, hook grip, rock-paper-scissors | `left_new3.py` |
| `left_tip_pinch.py` | Thumb-to-fingertip pinch for each finger | `tiptouching.py` |
| `left_thumb_pinch.py` | Thumb-tip positioning for pinch, with position read-back | `thumbtip.py` |

## bimanual/
| File | What it does | Original name |
|------|--------------|---------------|
| `bimanual_demos.py` | Both buses at once: mirrored grasp, count 1–10, eight-finger wave, dual tip pinches, bimanual handover, starburst | `bothhands.py` |

## teleop/ — Apple Vision Pro
| File | What it does |
|------|--------------|
| `hand_config.py` | Shared constants: ports, IDs, control-table addresses, verified OPEN/CLOSE tables, ARKit joint chains, retargeting + clamping functions |
| `test_avp_stream.py` | Connects to the Vision Pro and prints incoming keys — run before powering motors |
| `avp_left_hand_teleop.py` | Left hand only (COM10), bus voltage diagnostics, EMA smoothing |
| `avp_bimanual_teleop.py` | Both hands (COM9 + COM10) at 50 Hz; `USE_MOCK_SIMULATOR = True` drives a synthetic hand for offline testing |
| `standalone/avp_bimanual_teleop.py` | Latest single-file bimanual version (no `hand_config` import) |
| `standalone/avp_left_hand_teleop.py` | Single-file left-hand version (originally `avp_lefthnd.py`) |

Set `AVP_IP` / `AVP_TARGET` (`"YOUR_AVP_IP"`) to the IP shown in the Tracking Streamer app.

### Retargeting math
For each finger chain (wrist, MCP, PIP, DIP, tip) the flexion angle at a joint is the angle between
consecutive bone vectors. It is mapped to a curl ratio with a per-joint offset and span, e.g. for
fingers `r_mcp = clip((θ_mcp − 10°) / 75°, 0, 1)` and for the thumb `r_mcp = clip((θ_mcp − 15°) / 45°, 0, 1)`.
Each motor target is `open + r · (close − open)`, clamped to `[min(open, close), max(open, close)]`,
so a tracking glitch can never drive a joint past its calibrated limit. Both MCP motors of a finger
follow the MCP ratio; PIP and DIP follow their own.

## archive/
`right_grasp_old.py` — earlier copy of `right_grasp.py` (was saved as `right_grasp.txt`).
