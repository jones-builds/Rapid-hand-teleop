import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (RIGHT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM9'   # Will auto-prompt if this port isn't found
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

# Motors exceeding [0, 4095] bounds requiring Extended Position Control Mode (Mode 4):
# - Motor 1  (Index MCP B): backward = -368 (signed 32-bit from 4294966928)
# - Motor 3  (Index DIP):   flex = 4502 (> 4095)
# - Motor 7  (Middle DIP):  flex = 4201 (> 4095)
# - Motor 15 (Pinky DIP):   flex = 4252 (> 4095)
EXTENDED_MODE_MOTORS = [1, 3, 7, 15]

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108  # Soft S-curve acceleration
ADDR_PROFILE_VELOCITY = 112  # Controlled velocity profile
ADDR_GOAL_POSITION   = 116

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4    # Multi-turn support for positions < 0 or > 4095

# Dynamic Trajectory Profile Settings
SLOW_VELOCITY = 56   # Controlled speed profile
SMOOTH_ACCEL  = 20   # Soft S-curve acceleration

# ==============================================================================
# VERIFIED RIGHT HAND CALIBRATION VALUES (SIGNED 32-BIT NORMALIZED)
# ==============================================================================
# 1. Right Index Finger (IDs 0-3) - Motors 1 & 3 use Mode 4
RIGHT_INDEX_MCP_NEUTRAL  = (2945, 1698)
RIGHT_INDEX_MCP_BACKWARD = (2821, -368)
RIGHT_INDEX_PIP          = {'extend': 1604, 'flex': 2375}
RIGHT_INDEX_DIP          = {'extend': 3658, 'flex': 4502}

# 2. Right Middle Finger (IDs 4-7) - Motor 7 uses Mode 4
RIGHT_MIDDLE_MCP_NEUTRAL  = (1492, 1626)
RIGHT_MIDDLE_MCP_BACKWARD = (634, 518)
RIGHT_MIDDLE_PIP          = {'extend': 2664, 'flex': 3439}
RIGHT_MIDDLE_DIP          = {'extend': 3511, 'flex': 4201}

# 3. Right Ring Finger (IDs 8-11)
RIGHT_RING_MCP_NEUTRAL  = (2030, 2414)
RIGHT_RING_MCP_BACKWARD = (918, 1229)
RIGHT_RING_PIP          = {'extend': 2674, 'flex': 3451}
RIGHT_RING_DIP          = {'extend': 316,  'flex': 1089}

# 4. Right Pinky Finger (IDs 12-15) - Motor 15 uses Mode 4
RIGHT_PINKY_MCP_NEUTRAL  = (1170, 2901)
RIGHT_PINKY_MCP_BACKWARD = (404, 1788)
RIGHT_PINKY_PIP          = {'extend': 440,  'flex': 1396}
RIGHT_PINKY_DIP          = {'extend': 3513, 'flex': 4252}

# 5. Right Thumb Finger (IDs 16-19)
RIGHT_THUMB_MCP_NEUTRAL  = (1242, 1371)
RIGHT_THUMB_MCP_FORWARD  = (750, 560)
RIGHT_THUMB_MCP_BACKWARD = (942, 1431)
RIGHT_THUMB_PIP          = {'extend': 1642, 'flex': 850}
RIGHT_THUMB_DIP          = {'extend': 2559, 'flex': 1475}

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
    print("Available COM ports detected on this PC:")
    for idx, p in enumerate(serial.tools.list_ports.comports(), start=1):
        print(f"  {idx}. {p.device} - {p.description}")
    choice = input("\nEnter the COM port name to use (e.g. COM9): ").strip().upper()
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

# Step 1: Disable torque across all 20 motors to update Operating Modes safely
for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)

# Step 2: Set baseline Position Control Mode (Mode 3) for all motors
for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

# Step 3: Enable Extended Position Control Mode (Mode 4) on Motors 1, 3, 7, and 15
for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

# Step 4: Configure trajectory profiles and enable torque across all 20 motors
for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# HELPER FUNCTIONS (WITH SIGNED 32-BIT PACKING FOR NEGATIVE TICKS)
# ==============================================================================
def sync_write_motors(targets):
    """Sends target position payload to specified motors (handles negative multi-turn ticks)."""
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        # Convert signed Python int to unsigned 32-bit two's complement for Dynamixel SDK
        val = int(goal_pos) & 0xFFFFFFFF
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def set_right_hand_home():
    """Sends all 20 Right Hand motors simultaneously to their straight open baseline pose."""
    print("\n[HOMING] Resetting all 20 motors on Right Hand (Straight Open Baseline)...")
    home_payload = {
        # Index (0-3)
        0: RIGHT_INDEX_MCP_NEUTRAL[0],   1: RIGHT_INDEX_MCP_NEUTRAL[1],
        2: RIGHT_INDEX_PIP['extend'],    3: RIGHT_INDEX_DIP['extend'],
        # Middle (4-7)
        4: RIGHT_MIDDLE_MCP_NEUTRAL[0],  5: RIGHT_MIDDLE_MCP_NEUTRAL[1],
        6: RIGHT_MIDDLE_PIP['extend'],   7: RIGHT_MIDDLE_DIP['extend'],
        # Ring (8-11)
        8: RIGHT_RING_MCP_NEUTRAL[0],    9: RIGHT_RING_MCP_NEUTRAL[1],
        10: RIGHT_RING_PIP['extend'],    11: RIGHT_RING_DIP['extend'],
        # Pinky (12-15)
        12: RIGHT_PINKY_MCP_NEUTRAL[0],  13: RIGHT_PINKY_MCP_NEUTRAL[1],
        14: RIGHT_PINKY_PIP['extend'],   15: RIGHT_PINKY_DIP['extend'],
        # Thumb (16-19)
        16: RIGHT_THUMB_MCP_NEUTRAL[0],  17: RIGHT_THUMB_MCP_NEUTRAL[1],
        18: RIGHT_THUMB_PIP['extend'],   19: RIGHT_THUMB_DIP['extend']
    }
    sync_write_motors(home_payload)

# ==============================================================================
# FINGER MOTION ROUTINES
# ==============================================================================
def move_finger_sequence(name, ids, mcp_neutral, mcp_bwd, pip_range, dip_range):
    """Executes continuous flex sequence for Index, Middle, Ring, or Pinky finger."""
    print(f"\n--- [ROUTINE] Right {name} Finger (IDs {ids[0]}-{ids[3]}) ---")

    print(f"  -> [Right {name}] Moving MCP Joint Backward/Flexed...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['extend'], ids[3]: dip_range['extend']
    })
    time.sleep(1.2)

    print(f"  -> [Right {name}] Flexing PIP Joint (ID {ids[2]})...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['flex'], ids[3]: dip_range['extend']
    })
    time.sleep(1.2)

    print(f"  -> [Right {name}] Flexing DIP Tip Joint (ID {ids[3]})...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['flex'], ids[3]: dip_range['flex']
    })
    time.sleep(1.2)

    print(f"  -> [Right {name}] Returning all joints back to Extended Neutral...")
    sync_write_motors({
        ids[0]: mcp_neutral[0], ids[1]: mcp_neutral[1],
        ids[2]: pip_range['extend'], ids[3]: dip_range['extend']
    })
    time.sleep(1.5)

def move_right_thumb_sequence():
    """Executes Right Thumb routine (IDs 16-19)."""
    print("\n--- [ROUTINE] Right Thumb Finger (IDs 16-19) ---")

    print("  -> [Right Thumb] MCP Forward Sweep...")
    sync_write_motors({
        16: RIGHT_THUMB_MCP_FORWARD[0], 17: RIGHT_THUMB_MCP_FORWARD[1],
        18: RIGHT_THUMB_PIP['extend'],  19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Right Thumb] MCP Backward Sweep...")
    sync_write_motors({
        16: RIGHT_THUMB_MCP_BACKWARD[0], 17: RIGHT_THUMB_MCP_BACKWARD[1],
        18: RIGHT_THUMB_PIP['extend'],   19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Right Thumb] MCP Neutral & Flexing PIP (ID 18)...")
    sync_write_motors({
        16: RIGHT_THUMB_MCP_NEUTRAL[0], 17: RIGHT_THUMB_MCP_NEUTRAL[1],
        18: RIGHT_THUMB_PIP['flex'],    19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Right Thumb] Flexing DIP Tip Joint (ID 19)...")
    sync_write_motors({
        16: RIGHT_THUMB_MCP_NEUTRAL[0], 17: RIGHT_THUMB_MCP_NEUTRAL[1],
        18: RIGHT_THUMB_PIP['flex'],    19: RIGHT_THUMB_DIP['flex']
    })
    time.sleep(1.2)

    print("  -> [Right Thumb] Returning Thumb to Extended Start Pose...")
    sync_write_motors({
        16: RIGHT_THUMB_MCP_NEUTRAL[0], 17: RIGHT_THUMB_MCP_NEUTRAL[1],
        18: RIGHT_THUMB_PIP['extend'],  19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(1.5)

def close_and_open_all_right(hold_seconds=3.0):
    """Closes all 5 Right Hand fingers together, holds, and opens cleanly."""
    print("\n--- [ROUTINE] Right Hand Simultaneous Power Grasp & Open ---")

    print("  -> [Stage 1/2] Flexing all MCP joints & opposing Right Thumb...")
    sync_write_motors({
        0: RIGHT_INDEX_MCP_BACKWARD[0],  1: RIGHT_INDEX_MCP_BACKWARD[1],
        4: RIGHT_MIDDLE_MCP_BACKWARD[0], 5: RIGHT_MIDDLE_MCP_BACKWARD[1],
        8: RIGHT_RING_MCP_BACKWARD[0],   9: RIGHT_RING_MCP_BACKWARD[1],
        12: RIGHT_PINKY_MCP_BACKWARD[0], 13: RIGHT_PINKY_MCP_BACKWARD[1],
        16: RIGHT_THUMB_MCP_FORWARD[0],  17: RIGHT_THUMB_MCP_FORWARD[1]
    })
    time.sleep(1.1)

    print("  -> [Stage 2/2] Curling all PIP & DIP joints into closed fist...")
    sync_write_motors({
        2: RIGHT_INDEX_PIP['flex'],   3: RIGHT_INDEX_DIP['flex'],
        6: RIGHT_MIDDLE_PIP['flex'],  7: RIGHT_MIDDLE_DIP['flex'],
        10: RIGHT_RING_PIP['flex'],   11: RIGHT_RING_DIP['flex'],
        14: RIGHT_PINKY_PIP['flex'],  15: RIGHT_PINKY_DIP['flex'],
        18: RIGHT_THUMB_PIP['flex'],  19: RIGHT_THUMB_DIP['flex']
    })
    time.sleep(hold_seconds)

    print("  -> [Opening] Extending PIP & DIP joints first...")
    sync_write_motors({
        2: RIGHT_INDEX_PIP['extend'],   3: RIGHT_INDEX_DIP['extend'],
        6: RIGHT_MIDDLE_PIP['extend'],  7: RIGHT_MIDDLE_DIP['extend'],
        10: RIGHT_RING_PIP['extend'],   11: RIGHT_RING_DIP['extend'],
        14: RIGHT_PINKY_PIP['extend'],  15: RIGHT_PINKY_DIP['extend'],
        18: RIGHT_THUMB_PIP['extend'],  19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(0.9)

    set_right_hand_home()
    time.sleep(2.0)

# ==============================================================================
# MAIN MASTER CONTROL EXECUTION (RIGHT HAND)
# ==============================================================================
try:
    print("\n==================================================================")
    print("   RAPID-HAND MASTER CONTROL SUITE - RIGHT HAND (MOTORS 0-19)     ")
    print("==================================================================")

    # Step 0: Initial full hand extended home pass
    set_right_hand_home()
    time.sleep(2.5)

    # Sequence 1: Right Index Finger (IDs 0 - 3)
    move_finger_sequence(
        "Index", RIGHT_INDEX_MOTORS,
        RIGHT_INDEX_MCP_NEUTRAL, RIGHT_INDEX_MCP_BACKWARD,
        RIGHT_INDEX_PIP, RIGHT_INDEX_DIP
    )

    # Sequence 2: Right Middle Finger (IDs 4 - 7)
    move_finger_sequence(
        "Middle", RIGHT_MIDDLE_MOTORS,
        RIGHT_MIDDLE_MCP_NEUTRAL, RIGHT_MIDDLE_MCP_BACKWARD,
        RIGHT_MIDDLE_PIP, RIGHT_MIDDLE_DIP
    )

    # Sequence 3: Right Ring Finger (IDs 8 - 11)
    move_finger_sequence(
        "Ring", RIGHT_RING_MOTORS,
        RIGHT_RING_MCP_NEUTRAL, RIGHT_RING_MCP_BACKWARD,
        RIGHT_RING_PIP, RIGHT_RING_DIP
    )

    # Sequence 4: Right Pinky Finger (IDs 12 - 15)
    move_finger_sequence(
        "Pinky", RIGHT_PINKY_MOTORS,
        RIGHT_PINKY_MCP_NEUTRAL, RIGHT_PINKY_MCP_BACKWARD,
        RIGHT_PINKY_PIP, RIGHT_PINKY_DIP
    )

    # Sequence 5: Right Thumb Finger (IDs 16 - 19)
    move_right_thumb_sequence()

    # Sequence 6: Full Hand Simultaneous Close & Open
    close_and_open_all_right(hold_seconds=3.0)

    print("\n--- Right Hand Master Routine Completed Successfully ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nSafely disabling torque on all 20 motors of Right Hand and closing port...")
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")