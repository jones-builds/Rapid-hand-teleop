import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM10'  # Auto-prompts with port menu if not found
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

# Motor ID Assignments (Left Hand: IDs 21 to 40)
LEFT_INDEX_MOTORS  = [21, 22, 23, 24]
LEFT_MIDDLE_MOTORS = [25, 26, 27, 28]
LEFT_RING_MOTORS   = [29, 30, 31, 32]
LEFT_PINKY_MOTORS  = [33, 34, 35, 36]
LEFT_THUMB_MOTORS  = [37, 38, 39, 40]

ALL_LEFT_MOTORS = (
    LEFT_INDEX_MOTORS + LEFT_MIDDLE_MOTORS +
    LEFT_RING_MOTORS + LEFT_PINKY_MOTORS + LEFT_THUMB_MOTORS
)

# Motors exceeding 4095 ticks requiring Extended Position Control Mode (Mode 4):
# - Motor 25 (Middle MCP A): backward = 4427 (> 4095)
# - Motor 30 (Ring MCP B):   backward = 5058 (> 4095)
# - Motor 34 (Pinky MCP B):  backward = 4794 (> 4095)
# - Motor 37 (Thumb MCP A):  forward  = 4424 (> 4095)
EXTENDED_MODE_MOTORS = [25, 30, 34, 37]

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION    = 116

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

SLOW_VELOCITY = 75   # Smooth responsive speed for gestures
SMOOTH_ACCEL  = 25   # Soft S-curve acceleration

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Left Index Finger (IDs 21-24)
LEFT_INDEX_MCP_NEUTRAL  = (933, 733)
LEFT_INDEX_MCP_BACKWARD = (1945, 1759)
LEFT_INDEX_PIP          = {'extend': 1963, 'flex': 3097}
LEFT_INDEX_DIP          = {'extend': 541,  'flex': 991}

# 2. Left Middle Finger (IDs 25-28) - Motor 25 uses Mode 4
LEFT_MIDDLE_MCP_NEUTRAL  = (3503, 2661)
LEFT_MIDDLE_MCP_BACKWARD = (4427, 3623)
LEFT_MIDDLE_PIP          = {'extend': 2555, 'flex': 3529}
LEFT_MIDDLE_DIP          = {'extend': 3496, 'flex': 4075}

# 3. Left Ring Finger (IDs 29-32) - Motor 30 uses Mode 4
LEFT_RING_MCP_NEUTRAL  = (1085, 4020)
LEFT_RING_MCP_BACKWARD = (2014, 5058)
LEFT_RING_PIP          = {'extend': 2542, 'flex': 3510}
LEFT_RING_DIP          = {'extend': 1559, 'flex': 2150}

# 4. Left Pinky Finger (IDs 33-36) - Motor 34 uses Mode 4
LEFT_PINKY_MCP_NEUTRAL  = (1740, 3856)
LEFT_PINKY_MCP_BACKWARD = (2631, 4794)
LEFT_PINKY_PIP          = {'extend': 2005, 'flex': 3031}
LEFT_PINKY_DIP          = {'extend': 1533, 'flex': 2069}

# 5. Left Thumb Finger (IDs 37-40) - Newly Calibrated (Motor 37 uses Mode 4)
LEFT_THUMB_MCP_NEUTRAL  = (3695, 2553)
LEFT_THUMB_MCP_FORWARD  = (4424, 3383)
LEFT_THUMB_MCP_BACKWARD = (3996, 2669)
LEFT_THUMB_PIP          = {'extend': 3008, 'flex': 3714}
LEFT_THUMB_DIP          = {'extend': 1503, 'flex': 314}

# Finger Lookup Table
FINGERS = {
    "Index": {
        "ids": LEFT_INDEX_MOTORS,
        "open":  [LEFT_INDEX_MCP_NEUTRAL[0],  LEFT_INDEX_MCP_NEUTRAL[1],  LEFT_INDEX_PIP['extend'], LEFT_INDEX_DIP['extend']],
        "close": [LEFT_INDEX_MCP_BACKWARD[0], LEFT_INDEX_MCP_BACKWARD[1], LEFT_INDEX_PIP['flex'],   LEFT_INDEX_DIP['flex']]
    },
    "Middle": {
        "ids": LEFT_MIDDLE_MOTORS,
        "open":  [LEFT_MIDDLE_MCP_NEUTRAL[0],  LEFT_MIDDLE_MCP_NEUTRAL[1],  LEFT_MIDDLE_PIP['extend'], LEFT_MIDDLE_DIP['extend']],
        "close": [LEFT_MIDDLE_MCP_BACKWARD[0], LEFT_MIDDLE_MCP_BACKWARD[1], LEFT_MIDDLE_PIP['flex'],   LEFT_MIDDLE_DIP['flex']]
    },
    "Ring": {
        "ids": LEFT_RING_MOTORS,
        "open":  [LEFT_RING_MCP_NEUTRAL[0],  LEFT_RING_MCP_NEUTRAL[1],  LEFT_RING_PIP['extend'], LEFT_RING_DIP['extend']],
        "close": [LEFT_RING_MCP_BACKWARD[0], LEFT_RING_MCP_BACKWARD[1], LEFT_RING_PIP['flex'],   LEFT_RING_DIP['flex']]
    },
    "Pinky": {
        "ids": LEFT_PINKY_MOTORS,
        "open":  [LEFT_PINKY_MCP_NEUTRAL[0],  LEFT_PINKY_MCP_NEUTRAL[1],  LEFT_PINKY_PIP['extend'], LEFT_PINKY_DIP['extend']],
        "close": [LEFT_PINKY_MCP_BACKWARD[0], LEFT_PINKY_MCP_BACKWARD[1], LEFT_PINKY_PIP['flex'],   LEFT_PINKY_DIP['flex']]
    },
    "Thumb": {
        "ids": LEFT_THUMB_MOTORS,
        "open":  [LEFT_THUMB_MCP_NEUTRAL[0], LEFT_THUMB_MCP_NEUTRAL[1], LEFT_THUMB_PIP['extend'], LEFT_THUMB_DIP['extend']],
        "close": [LEFT_THUMB_MCP_FORWARD[0], LEFT_THUMB_MCP_FORWARD[1], LEFT_THUMB_PIP['flex'],   LEFT_THUMB_DIP['flex']]
    }
}

# ==============================================================================
# AUTO-DETECT / SELECT ACTIVE COM PORT
# ==============================================================================
available_ports = [p.device for p in serial.tools.list_ports.comports()]

if PREFERRED_PORT in available_ports:
    DEVICENAME = PREFERRED_PORT
else:
    print(f"\n[WARNING] Preferred port '{PREFERRED_PORT}' not found.")
    if not available_ports:
        print("[ERROR] No serial/USB COM ports detected! Check USB cable and power.")
        sys.exit(1)
    for idx, p in enumerate(serial.tools.list_ports.comports(), start=1):
        print(f"  {idx}. {p.device} - {p.description}")
    choice = input("\nEnter COM port name (e.g. COM9): ").strip().upper()
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}"

# ==============================================================================
# HARDWARE INITIALIZATION & BUS SETUP
# ==============================================================================
portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to initialize port {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# SYNCHRONIZED 20-MOTOR POSE & INTERPOLATION HELPERS
# ==============================================================================
def sync_write_motors(targets):
    """Packs and sends a single simultaneous GroupSyncWrite packet."""
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos) & 0xFFFFFFFF
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def lerp(a, b, t):
    """Linearly interpolates integer tick position between open (a) and closed (b)."""
    return int(round(a + t * (b - a)))

def set_all_open():
    """Homes all 20 Left Hand motors simultaneously to neutral open pose."""
    targets = {}
    for data in FINGERS.values():
        for m_id, pos in zip(data["ids"], data["open"]):
            targets[m_id] = pos
    sync_write_motors(targets)

# ==============================================================================
# ACTION 1: INDIVIDUAL FINGER CLOSE & OPEN
# ==============================================================================
def test_individual_fingers():
    print("\n[ACTION 1] Individual Finger Close & Open Sequence...")
    for name, data in FINGERS.items():
        print(f"  -> Closing {name} (IDs {data['ids'][0]}-{data['ids'][3]})...")
        sync_write_motors(dict(zip(data["ids"], data["close"])))
        time.sleep(1.2)

        print(f"  -> Opening {name}...")
        sync_write_motors(dict(zip(data["ids"], data["open"])))
        time.sleep(1.1)

# ==============================================================================
# ACTION 2: WHOLE-HAND SIMULTANEOUS GRASP & OPEN
# ==============================================================================
def full_hand_grasp(hold_seconds=3.0):
    print(f"\n[ACTION 2] Full Hand Simultaneous Grasp & {hold_seconds:.0f}s Hold...")
    # Stage 1: Flex MCP bases & sweep Thumb across palm
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0],  22: LEFT_INDEX_MCP_BACKWARD[1],
        25: LEFT_MIDDLE_MCP_BACKWARD[0], 26: LEFT_MIDDLE_MCP_BACKWARD[1],
        29: LEFT_RING_MCP_BACKWARD[0],   30: LEFT_RING_MCP_BACKWARD[1],
        33: LEFT_PINKY_MCP_BACKWARD[0],  34: LEFT_PINKY_MCP_BACKWARD[1],
        37: LEFT_THUMB_MCP_FORWARD[0],   38: LEFT_THUMB_MCP_FORWARD[1]
    })
    time.sleep(1.0)

    # Stage 2: Curl all PIP & DIP joints into closed fist
    sync_write_motors({
        23: LEFT_INDEX_PIP['flex'],  24: LEFT_INDEX_DIP['flex'],
        27: LEFT_MIDDLE_PIP['flex'], 28: LEFT_MIDDLE_DIP['flex'],
        31: LEFT_RING_PIP['flex'],   32: LEFT_RING_DIP['flex'],
        35: LEFT_PINKY_PIP['flex'],  36: LEFT_PINKY_DIP['flex'],
        39: LEFT_THUMB_PIP['flex'],  40: LEFT_THUMB_DIP['flex']
    })
    time.sleep(hold_seconds)

    # Stage 1 Release: Extend distal PIP & DIP joints first
    print("  -> Opening Full Hand...")
    sync_write_motors({
        23: LEFT_INDEX_PIP['extend'],  24: LEFT_INDEX_DIP['extend'],
        27: LEFT_MIDDLE_PIP['extend'], 28: LEFT_MIDDLE_DIP['extend'],
        31: LEFT_RING_PIP['extend'],   32: LEFT_RING_DIP['extend'],
        35: LEFT_PINKY_PIP['extend'],  36: LEFT_PINKY_DIP['extend'],
        39: LEFT_THUMB_PIP['extend'],  40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(0.9)

    # Stage 2 Release: Return all MCP joints to straight neutral
    set_all_open()
    time.sleep(1.3)

# ==============================================================================
# ACTION 3: PRECISION TRIPOD PINCH (THUMB + INDEX + MIDDLE)
# ==============================================================================
def precision_tripod_pinch(hold_seconds=2.5):
    print("\n[ACTION 3] Precision Tripod Pinch (Thumb + Index + Middle)...")
    targets = {}
    # Tuck Ring & Pinky fully into palm
    for name in ["Ring", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))

    # Oppose Thumb forward with partial PIP/DIP curve
    targets.update({
        37: LEFT_THUMB_MCP_FORWARD[0],
        38: LEFT_THUMB_MCP_FORWARD[1],
        39: lerp(LEFT_THUMB_PIP['extend'], LEFT_THUMB_PIP['flex'], 0.45),
        40: lerp(LEFT_THUMB_DIP['extend'], LEFT_THUMB_DIP['flex'], 0.45),
    })

    # Curve Index & Middle ~60% to meet Thumb pad
    for name in ["Index", "Middle"]:
        for m_id, o_pos, c_pos in zip(FINGERS[name]["ids"], FINGERS[name]["open"], FINGERS[name]["close"]):
            targets[m_id] = lerp(o_pos, c_pos, 0.58)

    sync_write_motors(targets)
    time.sleep(hold_seconds)
    set_all_open()
    time.sleep(1.3)

# ==============================================================================
# ACTION 4: SEQUENTIAL FINGER WAVE (PIANO ROLL)
# ==============================================================================
def finger_wave():
    print("\n[ACTION 4] Sequential Finger Wave (Pinky -> Index & Return)...")
    wave_order = ["Pinky", "Ring", "Middle", "Index"]

    for name in wave_order:
        sync_write_motors(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))
        time.sleep(0.25)
    time.sleep(0.8)

    for name in reversed(wave_order):
        sync_write_motors(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
        time.sleep(0.25)
    time.sleep(1.2)

# ==============================================================================
# ACTION 5: THUMBS-UP GESTURE
# ==============================================================================
def thumbs_up(hold_seconds=2.5):
    print("\n[ACTION 5] Thumbs-Up Gesture...")
    targets = {}
    for name in ["Index", "Middle", "Ring", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))

    # Extend Thumb straight and slightly outward/backward
    targets.update({
        37: LEFT_THUMB_MCP_BACKWARD[0],
        38: LEFT_THUMB_MCP_BACKWARD[1],
        39: LEFT_THUMB_PIP['extend'],
        40: LEFT_THUMB_DIP['extend']
    })
    sync_write_motors(targets)
    time.sleep(hold_seconds)
    set_all_open()
    time.sleep(1.3)

# ==============================================================================
# ACTION 6: PEACE / VICTORY SIGN
# ==============================================================================
def peace_sign(hold_seconds=2.5):
    print("\n[ACTION 6] Peace / Victory Sign...")
    targets = {}
    # Index & Middle extended straight
    for name in ["Index", "Middle"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
    # Ring, Pinky & Thumb closed across palm
    for name in ["Ring", "Pinky", "Thumb"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))

    sync_write_motors(targets)
    time.sleep(hold_seconds)
    set_all_open()
    time.sleep(1.3)

# ==============================================================================
# ACTION 7: ROCK-ON HORNS -> OK RING PINCH TRANSITION
# ==============================================================================
def rock_and_ok_combo(hold_seconds=2.0):
    print("\n[ACTION 7] Rock-On Horns -> OK Ring Pinch Combo...")
    # Pose A: Rock-On (Index + Pinky extended; Middle + Ring + Thumb tucked)
    rock_targets = {}
    for name in ["Index", "Pinky"]:
        rock_targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
    for name in ["Middle", "Ring", "Thumb"]:
        rock_targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))

    sync_write_motors(rock_targets)
    time.sleep(hold_seconds)

    # Pose B: OK Sign (Thumb + Index tips touch in a circle; Middle, Ring, Pinky open)
    print("  -> Morphing into OK Pinch...")
    ok_targets = {}
    for name in ["Middle", "Ring", "Pinky"]:
        ok_targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))

    ok_targets.update({
        # Thumb forward and curved ~55%
        37: LEFT_THUMB_MCP_FORWARD[0],
        38: LEFT_THUMB_MCP_FORWARD[1],
        39: lerp(LEFT_THUMB_PIP['extend'], LEFT_THUMB_PIP['flex'], 0.55),
        40: lerp(LEFT_THUMB_DIP['extend'], LEFT_THUMB_DIP['flex'], 0.65),
        # Index curved ~65% to form ring with Thumb
        21: lerp(LEFT_INDEX_MCP_NEUTRAL[0], LEFT_INDEX_MCP_BACKWARD[0], 0.65),
        22: lerp(LEFT_INDEX_MCP_NEUTRAL[1], LEFT_INDEX_MCP_BACKWARD[1], 0.65),
        23: lerp(LEFT_INDEX_PIP['extend'], LEFT_INDEX_PIP['flex'], 0.65),
        24: lerp(LEFT_INDEX_DIP['extend'], LEFT_INDEX_DIP['flex'], 0.65),
    })

    sync_write_motors(ok_targets)
    time.sleep(hold_seconds)
    set_all_open()
    time.sleep(1.3)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("      LEFT HAND (IDs 21-40) - FULL CALIBRATED GESTURE SUITE        ")
    print("==================================================================")

    print("\n[INIT] Homing all 20 motors to Open Neutral...")
    set_all_open()
    time.sleep(2.0)

    test_individual_fingers()
    full_hand_grasp(hold_seconds=3.0)
    precision_tripod_pinch(hold_seconds=2.5)
    finger_wave()
    thumbs_up(hold_seconds=2.5)
    peace_sign(hold_seconds=2.5)
    rock_and_ok_combo(hold_seconds=2.0)

    print("\n--- All Left Hand Routines Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 21-40 and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")