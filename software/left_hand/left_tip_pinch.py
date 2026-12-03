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
# - Motor 25 (Middle MCP A): 4540
# - Motor 30 (Ring MCP B):   5030
# - Motor 34 (Pinky MCP B):  4518
# - Motor 37 (Thumb MCP A):  4589
# - Motor 39 (Thumb PIP):    4275
EXTENDED_MODE_MOTORS = [25, 30, 34, 37, 39]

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

SMOOTH_VELOCITY = 75
SMOOTH_ACCEL    = 24

# ==============================================================================
# VERIFIED OPEN NEUTRAL & UPDATED TIP-PINCH POSES (IDs 21-40)
# ==============================================================================
OPEN_NEUTRAL = {
    21: 933,  22: 733,  23: 1963, 24: 541,   # Index
    25: 3503, 26: 2661, 27: 2555, 28: 3496,  # Middle
    29: 1085, 30: 4020, 31: 2542, 32: 1559,  # Ring
    33: 1740, 34: 3856, 35: 2005, 36: 1533,  # Pinky
    37: 3695, 38: 2553, 39: 3008, 40: 1503,  # Thumb
}

LEFT_TIP_PINCHES = {
    'Index':  {21: 1964, 22: 1724, 23: 2862, 24: 634,  37: 3702, 38: 2692, 39: 3741, 40: 346},
    'Middle': {25: 4540, 26: 3583, 27: 3390, 28: 4055, 37: 3782, 38: 2705, 39: 4254, 40: 783},
    'Ring':   {29: 2066, 30: 5030, 31: 3247, 32: 1779, 37: 4089, 38: 3169, 39: 4275, 40: 1294},
    'Pinky':  {33: 2626, 34: 4518, 35: 2993, 36: 1546, 37: 4589, 38: 3560, 39: 4122, 40: 1621},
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
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SMOOTH_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# POSE & INTERPOLATION HELPERS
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

def execute_tip_pinch(finger_name, hold_sec=1.3):
    """
    Moves the specified finger and thumb into their calibrated tip-to-tip pose
    while holding all other fingers open.
    """
    pinch_map = LEFT_TIP_PINCHES[finger_name]

    # Step 1: Open briefly to 35% hover so tips clear each other before switching
    hover_pose = OPEN_NEUTRAL.copy()
    for m_id, pinch_pos in pinch_map.items():
        hover_pose[m_id] = lerp(OPEN_NEUTRAL[m_id], pinch_pos, 0.35)
    sync_write_motors(hover_pose)
    time.sleep(0.55)

    # Step 2: Close into exact calibrated pad-to-pad contact
    full_pose = OPEN_NEUTRAL.copy()
    full_pose.update(pinch_map)
    sync_write_motors(full_pose)
    time.sleep(hold_sec)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("   LEFT HAND (IDs 21-40) - CALIBRATED TIP-TO-THUMB OPPOSITION     ")
    print("==================================================================")

    print("\n[INIT] Homing all 20 motors to Open Neutral...")
    sync_write_motors(OPEN_NEUTRAL)
    time.sleep(1.8)

    forward_order = ["Index", "Middle", "Ring", "Pinky"]

    print("\n[PASS 1] Forward Opposition: Index -> Middle -> Ring -> Pinky")
    for finger in forward_order:
        print(f"  -> Touching Thumb Tip + {finger} Tip...")
        execute_tip_pinch(finger, hold_sec=1.4)

    print("\n[PASS 2] Reverse Opposition: Pinky -> Ring -> Middle -> Index")
    for finger in reversed(forward_order):
        print(f"  -> Touching Thumb Tip + {finger} Tip...")
        execute_tip_pinch(finger, hold_sec=1.4)

    print("\n[END] Returning to Open Neutral...")
    sync_write_motors(OPEN_NEUTRAL)
    time.sleep(1.5)

    print("\n--- Tip-to-Thumb Sequence Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 21-40 and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")