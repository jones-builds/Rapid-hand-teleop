import sys
import time
import random
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM9'  # Auto-prompts with port menu if not found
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

# Motors exceeding 4095 ticks requiring Extended Position Control Mode (Mode 4)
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

DEFAULT_VELOCITY = 90
DEFAULT_ACCEL    = 30

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Left Index Finger (IDs 21-24)
LEFT_INDEX_MCP_NEUTRAL  = (933, 733)
LEFT_INDEX_MCP_BACKWARD = (1945, 1759)
LEFT_INDEX_PIP          = {'extend': 1963, 'flex': 3097}
LEFT_INDEX_DIP          = {'extend': 541,  'flex': 991}

# 2. Left Middle Finger (IDs 25-28)
LEFT_MIDDLE_MCP_NEUTRAL  = (3503, 2661)
LEFT_MIDDLE_MCP_BACKWARD = (4427, 3623)
LEFT_MIDDLE_PIP          = {'extend': 2555, 'flex': 3529}
LEFT_MIDDLE_DIP          = {'extend': 3496, 'flex': 4075}

# 3. Left Ring Finger (IDs 29-32)
LEFT_RING_MCP_NEUTRAL  = (1085, 4020)
LEFT_RING_MCP_BACKWARD = (2014, 5058)
LEFT_RING_PIP          = {'extend': 2542, 'flex': 3510}
LEFT_RING_DIP          = {'extend': 1559, 'flex': 2150}

# 4. Left Pinky Finger (IDs 33-36)
LEFT_PINKY_MCP_NEUTRAL  = (1740, 3856)
LEFT_PINKY_MCP_BACKWARD = (2631, 4794)
LEFT_PINKY_PIP          = {'extend': 2005, 'flex': 3031}
LEFT_PINKY_DIP          = {'extend': 1533, 'flex': 2069}

# 5. Left Thumb Finger (IDs 37-40)
LEFT_THUMB_MCP_NEUTRAL  = (3695, 2553)
LEFT_THUMB_MCP_FORWARD  = (4424, 3383)
LEFT_THUMB_MCP_BACKWARD = (3996, 2669)
LEFT_THUMB_PIP          = {'extend': 3008, 'flex': 3714}
LEFT_THUMB_DIP          = {'extend': 1503, 'flex': 314}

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

def set_bus_dynamics(velocity, accel):
    """Updates Profile Velocity & Acceleration across all 20 motors."""
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, accel)
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, velocity)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# CORE HELPERS
# ==============================================================================
def sync_write_motors(targets):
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
    return int(round(a + t * (b - a)))

def set_pose_ratios(ratios_dict):
    """Sets each finger to a curl ratio between 0.0 (open) and 1.0 (closed)."""
    targets = {}
    for name, ratio in ratios_dict.items():
        data = FINGERS[name]
        for m_id, o_pos, c_pos in zip(data["ids"], data["open"], data["close"]):
            targets[m_id] = lerp(o_pos, c_pos, ratio)
    sync_write_motors(targets)

def set_all_open():
    set_pose_ratios({"Index": 0.0, "Middle": 0.0, "Ring": 0.0, "Pinky": 0.0, "Thumb": 0.0})

# ==============================================================================
# PERFORMANCE 1: SEQUENTIAL THUMB-TO-FINGERTIP PINCH LADDER
# ==============================================================================
def performance_pinch_ladder():
    print("\n[PERFORMANCE 1] Thumb-to-Fingertip Pinch Ladder (Index <-> Pinky)...")
    # Tailored opposition parameters for each finger pad to meet the Thumb cleanly
    pinch_profiles = [
        ("Index",  0.65, 0.70, 0.50),
        ("Middle", 0.68, 0.80, 0.65),
        ("Ring",   0.72, 0.90, 0.80),
        ("Pinky",  0.78, 1.00, 0.95),
    ]
    sequence = pinch_profiles + list(reversed(pinch_profiles[:-1]))

    for target_finger, f_curl, t_mcp, t_distal in sequence:
        print(f"  -> Pinching Thumb + {target_finger}")
        targets = {}
        for name in ["Index", "Middle", "Ring", "Pinky"]:
            ratio = f_curl if name == target_finger else 0.0
            data = FINGERS[name]
            for m_id, o_pos, c_pos in zip(data["ids"], data["open"], data["close"]):
                targets[m_id] = lerp(o_pos, c_pos, ratio)

        # Position Thumb to meet the active fingertip
        targets.update({
            37: lerp(LEFT_THUMB_MCP_NEUTRAL[0], LEFT_THUMB_MCP_FORWARD[0], t_mcp),
            38: lerp(LEFT_THUMB_MCP_NEUTRAL[1], LEFT_THUMB_MCP_FORWARD[1], t_mcp),
            39: lerp(LEFT_THUMB_PIP['extend'], LEFT_THUMB_PIP['flex'], t_distal),
            40: lerp(LEFT_THUMB_DIP['extend'], LEFT_THUMB_DIP['flex'], t_distal),
        })
        sync_write_motors(targets)
        time.sleep(0.75)

    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# PERFORMANCE 2: ELASTIC FLICK / SNAP RELEASE
# ==============================================================================
def performance_index_flick(repeats=2):
    print("\n[PERFORMANCE 2] Pre-Loaded Index Flick & Snap Release...")
    for i in range(1, repeats + 1):
        print(f"  -> Flick #{i}: Loading Index against Thumb...")
        # Tuck Middle, Ring, Pinky; curl Index behind Thumb
        set_pose_ratios({"Index": 0.92, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 0.85})
        time.sleep(0.95)

        # Release Thumb and snap Index forward at high velocity
        set_bus_dynamics(velocity=190, accel=75)
        sync_write_motors({
            37: LEFT_THUMB_MCP_BACKWARD[0],
            38: LEFT_THUMB_MCP_BACKWARD[1],
            39: LEFT_THUMB_PIP['extend'],
            40: LEFT_THUMB_DIP['extend'],
            21: LEFT_INDEX_MCP_NEUTRAL[0],
            22: LEFT_INDEX_MCP_NEUTRAL[1],
            23: LEFT_INDEX_PIP['extend'],
            24: LEFT_INDEX_DIP['extend']
        })
        time.sleep(0.65)
        set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)

    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# PERFORMANCE 3: PIANO ARPEGGIO & RAPID TWO-FINGER TRILL
# ==============================================================================
def performance_piano_arpeggio_and_trill():
    print("\n[PERFORMANCE 3] Piano Arpeggio Roll & Index-Middle Trill...")
    set_bus_dynamics(velocity=150, accel=55)

    # Hover fingers slightly poised above imaginary keys (20% pre-curl)
    poised = {"Index": 0.20, "Middle": 0.20, "Ring": 0.20, "Pinky": 0.20, "Thumb": 0.15}
    set_pose_ratios(poised)
    time.sleep(0.7)

    # 1. Ascending arpeggio key-presses (Pinky -> Thumb)
    for key in ["Pinky", "Ring", "Middle", "Index", "Thumb"]:
        pressed = poised.copy()
        pressed[key] = 0.78
        set_pose_ratios(pressed)
        time.sleep(0.22)

    # 2. Rapid alternating trill between Index and Middle (4 cycles)
    print("  -> Executing Index / Middle Piano Trill...")
    for _ in range(4):
        trill_a = poised.copy()
        trill_a["Index"] = 0.78
        set_pose_ratios(trill_a)
        time.sleep(0.18)

        trill_b = poised.copy()
        trill_b["Middle"] = 0.78
        set_pose_ratios(trill_b)
        time.sleep(0.18)

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# PERFORMANCE 4: HOOK / BRIEFCASE CARRY GRIP (MCP FLAT, PIP+DIP CURLED)
# ==============================================================================
def performance_hook_grip(hold_sec=2.5):
    print("\n[PERFORMANCE 4] Mechanical Hook / Briefcase Carry Grip...")
    # Keep all MCP base joints at neutral (0% bend), curl only PIP & DIP joints
    sync_write_motors({
        21: LEFT_INDEX_MCP_NEUTRAL[0],  22: LEFT_INDEX_MCP_NEUTRAL[1],
        23: LEFT_INDEX_PIP['flex'],     24: LEFT_INDEX_DIP['flex'],

        25: LEFT_MIDDLE_MCP_NEUTRAL[0], 26: LEFT_MIDDLE_MCP_NEUTRAL[1],
        27: LEFT_MIDDLE_PIP['flex'],    28: LEFT_MIDDLE_DIP['flex'],

        29: LEFT_RING_MCP_NEUTRAL[0],   30: LEFT_RING_MCP_NEUTRAL[1],
        31: LEFT_RING_PIP['flex'],      32: LEFT_RING_DIP['flex'],

        33: LEFT_PINKY_MCP_NEUTRAL[0],  34: LEFT_PINKY_MCP_NEUTRAL[1],
        35: LEFT_PINKY_PIP['flex'],     36: LEFT_PINKY_DIP['flex'],

        37: LEFT_THUMB_MCP_BACKWARD[0], 38: LEFT_THUMB_MCP_BACKWARD[1],
        39: LEFT_THUMB_PIP['extend'],   40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(hold_sec)

    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# PERFORMANCE 5: RANDOMIZED ROCK - PAPER - SCISSORS FINALE
# ==============================================================================
def performance_rock_paper_scissors():
    print("\n[PERFORMANCE 5] Finale: Rock - Paper - Scissors!")
    set_bus_dynamics(velocity=150, accel=55)

    # 3-beat pump between closed fist and half-open fist
    for beat in ["Rock...", "Paper...", "Scissors..."]:
        print(f"  -> {beat}")
        set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
        time.sleep(0.45)
        set_pose_ratios({"Index": 0.45, "Middle": 0.45, "Ring": 0.45, "Pinky": 0.45, "Thumb": 0.45})
        time.sleep(0.35)

    choice = random.choice(["ROCK", "PAPER", "SCISSORS"])
    print(f"  => SHOOT! Left Hand throws: [{choice}]")

    if choice == "ROCK":
        set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    elif choice == "PAPER":
        set_all_open()
    else:  # SCISSORS
        set_pose_ratios({"Index": 0.0, "Middle": 0.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})

    time.sleep(2.5)
    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.0)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("    LEFT HAND (IDs 21-40) - DEXTEROUS SKILLS & GAME SHOWCASE      ")
    print("==================================================================")

    print("\n[INIT] Homing all 20 motors to Open Neutral...")
    set_all_open()
    time.sleep(1.6)

    performance_pinch_ladder()
    performance_index_flick(repeats=2)
    performance_piano_arpeggio_and_trill()
    performance_hook_grip(hold_sec=2.5)
    performance_rock_paper_scissors()

    print("\n--- All Left Hand Dexterous Performances Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 21-40 and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")