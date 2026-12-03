import sys
import time
import math
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (RIGHT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM10'   # Auto-prompts with port menu if not found
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

# Motor ID Assignments (Right Hand: IDs 0 to 19)
RIGHT_INDEX_MOTORS  = [0, 1, 2, 3]
RIGHT_MIDDLE_MOTORS = [4, 5, 6, 7]
RIGHT_RING_MOTORS   = [8, 9, 10, 11]
RIGHT_PINKY_MOTORS  = [12, 13, 14, 15]
RIGHT_THUMB_MOTORS  = [16, 17, 18, 19]

ALL_RIGHT_MOTORS = (
    RIGHT_INDEX_MOTORS + RIGHT_MIDDLE_MOTORS +
    RIGHT_RING_MOTORS + RIGHT_PINKY_MOTORS + RIGHT_THUMB_MOTORS
)

# Motors exceeding [0, 4095] requiring Extended Position Control Mode (Mode 4):
# - Motor 0  (Index MCP A):  -962 (< 0)
# - Motor 3  (Index DIP):    4345 (> 4095)
# - Motor 7  (Middle DIP):   4192 (> 4095)
# - Motor 13 (Pinky MCP B):  -225 (< 0)
# - Motor 15 (Pinky DIP):    4170 (> 4095)
# - Motor 16 (Thumb MCP A):  -615 (< 0)
EXTENDED_MODE_MOTORS = [0, 3, 7, 13, 15, 16]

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

DEFAULT_VELOCITY = 80
DEFAULT_ACCEL    = 26

# ==============================================================================
# VERIFIED RIGHT HAND CALIBRATION VALUES (IDs 0-19)
# ==============================================================================
# 1. Right Index Finger (IDs 0-3)
RIGHT_INDEX_MCP_NEUTRAL  = (29, 2268)
RIGHT_INDEX_MCP_BACKWARD = (-962, 1245)
RIGHT_INDEX_PIP          = {'extend': 1495, 'flex': 2504}
RIGHT_INDEX_DIP          = {'extend': 3481, 'flex': 4345}

# 2. Right Middle Finger (IDs 4-7)
RIGHT_MIDDLE_MCP_NEUTRAL  = (1610, 1381)
RIGHT_MIDDLE_MCP_BACKWARD = (494, 357)
RIGHT_MIDDLE_PIP          = {'extend': 2570, 'flex': 3590}
RIGHT_MIDDLE_DIP          = {'extend': 3496, 'flex': 4192}

# 3. Right Ring Finger (IDs 8-11)
RIGHT_RING_MCP_NEUTRAL  = (1504, 1487)
RIGHT_RING_MCP_BACKWARD = (392, 348)
RIGHT_RING_PIP          = {'extend': 2533, 'flex': 3504}
RIGHT_RING_DIP          = {'extend': 498, 'flex': 1255}

# 4. Right Pinky Finger (IDs 12-15)
RIGHT_PINKY_MCP_NEUTRAL  = (3787, 761)
RIGHT_PINKY_MCP_BACKWARD = (2822, -225)
RIGHT_PINKY_PIP          = {'extend': 514, 'flex': 1619}
RIGHT_PINKY_DIP          = {'extend': 3545, 'flex': 4170}

# 5. Right Thumb Finger (IDs 16-19)
RIGHT_THUMB_MCP_NEUTRAL  = (310, 2838)
RIGHT_THUMB_MCP_FORWARD  = (-615, 1911)
RIGHT_THUMB_MCP_BACKWARD = (129, 2903)
RIGHT_THUMB_PIP          = {'extend': 1481, 'flex': 638}
RIGHT_THUMB_DIP          = {'extend': 2670, 'flex': 1420}

# Calibrated Pad-to-Pad Fingertip Contacts
RIGHT_TIP_PINCHES = {
    'Index':  {0: -716, 1: 1327, 2: 2375, 3: 4092, 16: 504,  17: 1496, 18: 1478, 19: 1420},
    'Middle': {4: 642,  5: 421,  6: 3053, 7: 3903, 16: 228,  17: 1369, 18: 1381, 19: 1420},
    'Ring':   {8: 615,  9: 594,  10: 3217, 11: 1053, 16: -172, 17: 1514, 18: 1397, 19: 1419},
    'Pinky':  {12: 2840, 13: -202, 14: 1214, 15: 3851, 16: -532, 17: 1845, 18: 907, 19: 2046},
}

OPEN_NEUTRAL = {
    0: 29,    1: 2268,  2: 1495,  3: 3481,   # Index
    4: 1610,  5: 1381,  6: 2570,  7: 3496,   # Middle
    8: 1504,  9: 1487,  10: 2533, 11: 498,   # Ring
    12: 3787, 13: 761,  14: 514,  15: 3545,  # Pinky
    16: 310,  17: 2838, 18: 1481, 19: 2670,  # Thumb
}

FINGERS = {
    "Index": {
        "ids": RIGHT_INDEX_MOTORS,
        "open":  [RIGHT_INDEX_MCP_NEUTRAL[0],  RIGHT_INDEX_MCP_NEUTRAL[1],  RIGHT_INDEX_PIP['extend'], RIGHT_INDEX_DIP['extend']],
        "close": [RIGHT_INDEX_MCP_BACKWARD[0], RIGHT_INDEX_MCP_BACKWARD[1], RIGHT_INDEX_PIP['flex'],   RIGHT_INDEX_DIP['flex']]
    },
    "Middle": {
        "ids": RIGHT_MIDDLE_MOTORS,
        "open":  [RIGHT_MIDDLE_MCP_NEUTRAL[0],  RIGHT_MIDDLE_MCP_NEUTRAL[1],  RIGHT_MIDDLE_PIP['extend'], RIGHT_MIDDLE_DIP['extend']],
        "close": [RIGHT_MIDDLE_MCP_BACKWARD[0], RIGHT_MIDDLE_MCP_BACKWARD[1], RIGHT_MIDDLE_PIP['flex'],   RIGHT_MIDDLE_DIP['flex']]
    },
    "Ring": {
        "ids": RIGHT_RING_MOTORS,
        "open":  [RIGHT_RING_MCP_NEUTRAL[0],  RIGHT_RING_MCP_NEUTRAL[1],  RIGHT_RING_PIP['extend'], RIGHT_RING_DIP['extend']],
        "close": [RIGHT_RING_MCP_BACKWARD[0], RIGHT_RING_MCP_BACKWARD[1], RIGHT_RING_PIP['flex'],   RIGHT_RING_DIP['flex']]
    },
    "Pinky": {
        "ids": RIGHT_PINKY_MOTORS,
        "open":  [RIGHT_PINKY_MCP_NEUTRAL[0],  RIGHT_PINKY_MCP_NEUTRAL[1],  RIGHT_PINKY_PIP['extend'], RIGHT_PINKY_DIP['extend']],
        "close": [RIGHT_PINKY_MCP_BACKWARD[0], RIGHT_PINKY_MCP_BACKWARD[1], RIGHT_PINKY_PIP['flex'],   RIGHT_PINKY_DIP['flex']]
    },
    "Thumb": {
        "ids": RIGHT_THUMB_MOTORS,
        "open":  [RIGHT_THUMB_MCP_NEUTRAL[0], RIGHT_THUMB_MCP_NEUTRAL[1], RIGHT_THUMB_PIP['extend'], RIGHT_THUMB_DIP['extend']],
        "close": [RIGHT_THUMB_MCP_FORWARD[0], RIGHT_THUMB_MCP_FORWARD[1], RIGHT_THUMB_PIP['flex'],   RIGHT_THUMB_DIP['flex']]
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
    choice = input("\nEnter COM port name for RIGHT HAND (e.g. COM9): ").strip().upper()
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
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, accel)
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, velocity)

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# CORE HELPERS
# ==============================================================================
def sync_write_motors(targets):
    """Packs and sends a single simultaneous 20-motor GroupSyncWrite packet."""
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
    sync_write_motors(OPEN_NEUTRAL)

# ==============================================================================
# ACTION 1: INDIVIDUAL FINGER CLOSE & OPEN
# ==============================================================================
def action_individual_fingers():
    print("\n[ACTION 1] Right Hand Individual Finger Check...")
    for name, data in FINGERS.items():
        print(f"  -> Closing Right {name} (IDs {data['ids'][0]}-{data['ids'][3]})...")
        sync_write_motors(dict(zip(data["ids"], data["close"])))
        time.sleep(1.1)

        print(f"  -> Opening Right {name}...")
        sync_write_motors(dict(zip(data["ids"], data["open"])))
        time.sleep(1.0)

# ==============================================================================
# ACTION 2: CALIBRATED TIP-TO-THUMB OPPOSITION LADDER
# ==============================================================================
def action_tip_pinch_ladder():
    print("\n[ACTION 2] Calibrated Tip-to-Thumb Pinch Ladder (Index <-> Pinky)...")
    order = ["Index", "Middle", "Ring", "Pinky"]
    sequence = order + list(reversed(order[:-1]))

    for finger_name in sequence:
        print(f"  -> Touching Right Thumb Tip + {finger_name} Tip...")
        pinch_map = RIGHT_TIP_PINCHES[finger_name]

        # 35% hover clearance so tips don't collide during transitions
        hover_pose = OPEN_NEUTRAL.copy()
        for m_id, pinch_pos in pinch_map.items():
            hover_pose[m_id] = lerp(OPEN_NEUTRAL[m_id], pinch_pos, 0.35)
        sync_write_motors(hover_pose)
        time.sleep(0.5)

        full_pose = OPEN_NEUTRAL.copy()
        full_pose.update(pinch_map)
        sync_write_motors(full_pose)
        time.sleep(1.2)

    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# ACTION 3: WHOLE-HAND POWER GRASP & HOLD
# ==============================================================================
def action_full_hand_grasp(hold_sec=2.5):
    print(f"\n[ACTION 3] Full Right Hand Grasp & {hold_sec:.1f}s Hold...")
    # Stage 1: Flex MCP bases & sweep Thumb across palm
    sync_write_motors({
        0:  RIGHT_INDEX_MCP_BACKWARD[0],  1:  RIGHT_INDEX_MCP_BACKWARD[1],
        4:  RIGHT_MIDDLE_MCP_BACKWARD[0], 5:  RIGHT_MIDDLE_MCP_BACKWARD[1],
        8:  RIGHT_RING_MCP_BACKWARD[0],   9:  RIGHT_RING_MCP_BACKWARD[1],
        12: RIGHT_PINKY_MCP_BACKWARD[0],  13: RIGHT_PINKY_MCP_BACKWARD[1],
        16: RIGHT_THUMB_MCP_FORWARD[0],   17: RIGHT_THUMB_MCP_FORWARD[1]
    })
    time.sleep(1.0)

    # Stage 2: Curl all PIP & DIP joints into closed fist
    sync_write_motors({
        2:  RIGHT_INDEX_PIP['flex'],  3:  RIGHT_INDEX_DIP['flex'],
        6:  RIGHT_MIDDLE_PIP['flex'], 7:  RIGHT_MIDDLE_DIP['flex'],
        10: RIGHT_RING_PIP['flex'],   11: RIGHT_RING_DIP['flex'],
        14: RIGHT_PINKY_PIP['flex'],  15: RIGHT_PINKY_DIP['flex'],
        18: RIGHT_THUMB_PIP['flex'],  19: RIGHT_THUMB_DIP['flex']
    })
    time.sleep(hold_sec)

    # Release distal joints first, then MCP bases
    print("  -> Opening Full Right Hand...")
    sync_write_motors({
        2:  RIGHT_INDEX_PIP['extend'],  3:  RIGHT_INDEX_DIP['extend'],
        6:  RIGHT_MIDDLE_PIP['extend'], 7:  RIGHT_MIDDLE_DIP['extend'],
        10: RIGHT_RING_PIP['extend'],   11: RIGHT_RING_DIP['extend'],
        14: RIGHT_PINKY_PIP['extend'],  15: RIGHT_PINKY_DIP['extend'],
        18: RIGHT_THUMB_PIP['extend'],  19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(0.85)
    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# ACTION 4: SEQUENTIAL COUNTING (1 -> 2 -> 3 -> 4 -> 5)
# ==============================================================================
def action_count_one_to_five():
    print("\n[ACTION 4] Counting 1 -> 2 -> 3 -> 4 -> 5...")
    set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    time.sleep(1.2)

    for idx, name in enumerate(["Index", "Middle", "Ring", "Pinky", "Thumb"], start=1):
        print(f"  -> Count {idx}: Extending {name}")
        data = FINGERS[name]
        sync_write_motors(dict(zip(data["ids"], data["open"])))
        time.sleep(0.7)

    time.sleep(0.8)

# ==============================================================================
# ACTION 5: CONTINUOUS 40Hz SINUSOIDAL FINGER UNDULATION
# ==============================================================================
def action_sine_wave_ripple(duration_sec=5.0):
    print(f"\n[ACTION 5] Continuous Sinusoidal Finger Wave ({duration_sec:.1f}s)...")
    set_bus_dynamics(velocity=140, accel=50)

    finger_list = ["Index", "Middle", "Ring", "Pinky"]
    phase_step = math.pi / 3.0
    freq_hz = 0.65

    t_start = time.time()
    while (time.time() - t_start) < duration_sec:
        elapsed = time.time() - t_start
        ratios = {"Thumb": 0.15}
        for i, name in enumerate(finger_list):
            wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * freq_hz * elapsed - i * phase_step))
            ratios[name] = 0.05 + 0.80 * wave
        set_pose_ratios(ratios)
        time.sleep(0.025)

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# ACTION 6: THUMBS-UP -> PEACE SIGN -> WEB-SHOOTER COMBO
# ==============================================================================
def action_gesture_combo():
    print("\n[ACTION 6] Gesture Combo: Thumbs-Up -> Peace Sign -> Web-Shooter...")
    # 1. Thumbs-Up
    print("  -> Thumbs-Up!")
    targets = {}
    for name in ["Index", "Middle", "Ring", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))
    targets.update({
        16: RIGHT_THUMB_MCP_BACKWARD[0],
        17: RIGHT_THUMB_MCP_BACKWARD[1],
        18: RIGHT_THUMB_PIP['extend'],
        19: RIGHT_THUMB_DIP['extend']
    })
    sync_write_motors(targets)
    time.sleep(1.8)

    # 2. Peace Sign
    print("  -> Peace / Victory Sign!")
    set_pose_ratios({"Index": 0.0, "Middle": 0.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    time.sleep(1.8)

    # 3. Spider-Man Web-Shooter
    print("  -> Web-Shooter (Thwip!)")
    targets = {}
    for name in ["Index", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
    for name in ["Middle", "Ring"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))
    targets.update({
        16: RIGHT_THUMB_MCP_BACKWARD[0],
        17: RIGHT_THUMB_MCP_BACKWARD[1],
        18: RIGHT_THUMB_PIP['extend'],
        19: RIGHT_THUMB_DIP['extend']
    })
    sync_write_motors(targets)
    time.sleep(1.8)

    set_all_open()
    time.sleep(1.1)

# ==============================================================================
# ACTION 7: TENSION FIST -> STARBURST FINALE
# ==============================================================================
def action_starburst_finale():
    print("\n[ACTION 7] Finale: Tight Power Fist -> Snappy Starburst Open!")
    set_bus_dynamics(velocity=55, accel=18)
    set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    time.sleep(1.6)

    set_bus_dynamics(velocity=160, accel=60)
    targets = OPEN_NEUTRAL.copy()
    targets.update({
        16: RIGHT_THUMB_MCP_BACKWARD[0],
        17: RIGHT_THUMB_MCP_BACKWARD[1],
        18: RIGHT_THUMB_PIP['extend'],
        19: RIGHT_THUMB_DIP['extend']
    })
    sync_write_motors(targets)
    time.sleep(1.6)

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.0)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("     RIGHT HAND (IDs 0-19) - FULL CALIBRATED ACTION SUITE         ")
    print("==================================================================")

    print("\n[INIT] Homing all 20 motors to Open Neutral...")
    set_all_open()
    time.sleep(1.8)

    action_individual_fingers()
    action_tip_pinch_ladder()
    action_full_hand_grasp(hold_sec=2.5)
    action_count_one_to_five()
    action_sine_wave_ripple(duration_sec=5.0)
    action_gesture_combo()
    action_starburst_finale()

    print("\n--- All Right Hand Routines Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 0-19 and closing port...")
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")