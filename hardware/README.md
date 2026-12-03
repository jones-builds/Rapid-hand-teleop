# Hardware

## Bill of materials (both hands)

| Qty | Part | Notes |
|-----|------|-------|
| 40 | ROBOTIS DYNAMIXEL XL330-M288-T | 20 per hand, TTL, Protocol 2.0 |
| 2 | ROBOTIS U2D2 | USB ↔ TTL, one per hand |
| 2 | ROBOTIS U2D2 Power Hub Board | Injects external 5 V onto the TTL bus |
| 2 | 5 V DC switching power supply (SMPS) | One dedicated supply per hand |
| — | 3-pin DYNAMIXEL TTL cables | Daisy chain inside each finger |
| — | Bearings | Added at high-friction joints during the November rebuild |
| — | 3D-printed parts | Upstream RAPID-Hand parts; left hand mirrored and reprinted; modified gears/axles; calibration board; stand |

Upstream mechanical files: [SYSU-RoboticsLab/RAPID-Hand → RapidHandHardware/mechanical_structure](https://github.com/SYSU-RoboticsLab/RAPID-Hand).

## Wiring (per hand)

```
Laptop ──USB──► U2D2 ──TTL──► U2D2 Power Hub ◄── 5 V SMPS
                                   │
                    ┌──────────────┴──────────────┐
                 TTL branch A                 TTL branch B
            (daisy chain fingers)        (daisy chain fingers)
```

- Right hand: `COM9`, IDs 0–19, SMPS #1. Left hand: `COM10`, IDs 21–40, SMPS #2.
- Separate supplies keep a stall on one hand from browning out the other.
- Each motor was given its ID and set to 4 Mbps in DYNAMIXEL Wizard 2.0 before assembly.
- `Return Delay Time = 0` on every motor for the fastest bus turnaround.

## Operating modes

The XL330 in Position Control (Mode 3) accepts 0–4095 ticks (one turn). Joints whose calibrated
OPEN→CLOSE range crosses that boundary (negative ticks or > 4095) run in **Extended Position
Control (Mode 4)**: right IDs 0, 3, 7, 13, 15, 16 and left IDs 25, 30, 34, 37, 39.

## CAD

| Folder | Contents |
|--------|----------|
| `cad/solidworks/` | `Assem1.SLDASM`, finger parts `F5`, `F5813`, `G5813`, `5mmpin` |
| `cad/step/` | `Finger.STEP` (neutral format) |
| `cad/stl/` | Print-ready `F5`, `F8`, `T11`, `813`, `5mmpin` |
