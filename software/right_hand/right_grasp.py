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
# - Motor 1  (Index MCP B): backward = -560 (signed 32-bit from 4294966736)
# - Motor 3  (Index DIP):   flex = 4498 (> 4095)
# - Motor 7  (Middle DIP):  flex = 4200 (> 4095)
# - Motor 15 (Pinky DIP):   flex = 4187 (> 4095)
EXTENDED_MODE_MOTORS = [1, 3, 7, 15]

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION   = 116

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

SLOW_VELOCITY = 60   # Synchronized close/open speed
SMOOTH_ACCEL  = 20   # Soft S-curve acceleration

# Hold duration in closed fist position (seconds)
HOLD_CLOSED_SECONDS = 10.0

# ==============================================================================
# VERIFIED RIGHT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Right Index Finger (IDs 0-3) - Motors 1 & 3 use Mode 4
RIGHT_INDEX_MCP_NEUTRAL  = (3276, 1254)
RIGHT_INDEX_MCP_BACKWARD = (2945, -560)
RIGHT_INDEX_PIP          = {'extend': 1547, 'flex': 2364}
RIGHT_INDEX_DIP          = {'extend': 3429, 'flex': 4498}

# 2. Right Middle Finger (IDs 4-7) - Motor 7 uses Mode 4
RIGHT_MIDDLE_MCP_NEUTRAL  = (1820, 1605)
RIGHT_MIDDLE_MCP_BACKWARD = (1363, 554)
RIGHT_MIDDLE_PIP          = {'extend': 2592, 'flex': 3415}
RIGHT_MIDDLE_DIP          = {'extend': 3373, 'flex': 4200}

# 3. Right Ring Finger (IDs 8-11)
RIGHT_RING_MCP_NEUTRAL  = (1407, 2361)
RIGHT_RING_MCP_BACKWARD = (868, 1149)
RIGHT_RING_PIP          = {'extend': 2488, 'flex': 3391}
RIGHT_RING_DIP          = {'extend': 465,  'flex': 1197}

# 4. Right Pinky Finger (IDs 12-15) - Motor 15 uses Mode 4
RIGHT_PINKY_MCP_NEUTRAL  = (1173, 2868)
RIGHT_PINKY_MCP_BACKWARD = (370, 1764)
RIGHT_PINKY_PIP          = {'extend': 385,  'flex': 1447}
RIGHT_PINKY_DIP          = {'extend': 3521, 'flex': 4187}

# 5. Right Thumb Finger (IDs 16-19) - Previous Verified Calibration Retained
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

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# SYNCHRONIZED 20-MOTOR POSE HELPER
# ==============================================================================
def sync_write_motors(targets):
    """Dispatches a single GroupSyncWrite packet (handles negative 32-bit ticks)."""
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos) & 0xFFFFFFFF
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def set_all_right_open():
    """Opens all 5 Right Hand fingers simultaneously to straight neutral baseline."""
    sync_write_motors({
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
    })

def close_and_hold_right_hand(hold_seconds=10.0):
    """Closes all 5 Right Hand fingers together and holds closed for `hold_seconds`."""
    # Stage 1: Flex all MCP base joints together & sweep Right Thumb forward
    print("  -> [STAGE 1/2] Flexing all MCP base joints & opposing Right Thumb...")
    sync_write_motors({
        0: RIGHT_INDEX_MCP_BACKWARD[0],  1: RIGHT_INDEX_MCP_BACKWARD[1],
        4: RIGHT_MIDDLE_MCP_BACKWARD[0], 5: RIGHT_MIDDLE_MCP_BACKWARD[1],
        8: RIGHT_RING_MCP_BACKWARD[0],   9: RIGHT_RING_MCP_BACKWARD[1],
        12: RIGHT_PINKY_MCP_BACKWARD[0], 13: RIGHT_PINKY_MCP_BACKWARD[1],
        16: RIGHT_THUMB_MCP_FORWARD[0],  17: RIGHT_THUMB_MCP_FORWARD[1]
    })
    time.sleep(1.1)

    # Stage 2: Curl all PIP and DIP joints together into a full closed fist
    print("  -> [STAGE 2/2] Curling all PIP & DIP joints into closed fist...")
    sync_write_motors({
        2: RIGHT_INDEX_PIP['flex'],   3: RIGHT_INDEX_DIP['flex'],
        6: RIGHT_MIDDLE_PIP['flex'],  7: RIGHT_MIDDLE_DIP['flex'],
        10: RIGHT_RING_PIP['flex'],   11: RIGHT_RING_DIP['flex'],
        14: RIGHT_PINKY_PIP['flex'],  15: RIGHT_PINKY_DIP['flex'],
        18: RIGHT_THUMB_PIP['flex'],  19: RIGHT_THUMB_DIP['flex']
    })

    # Hold closed fist with live terminal countdown
    print(f"\n  [HOLDING CLOSED FIST FOR {int(hold_seconds)} SECONDS]")
    for remaining in range(int(hold_seconds), 0, -1):
        print(f"    Holding closed... {remaining:2d}s remaining", end="\r", flush=True)
        time.sleep(1.0)
    print("    Hold complete!                    ")

def open_right_hand_together():
    """Opens all 5 Right Hand fingers simultaneously back to open neutral."""
    # Stage 1: Extend all PIP & DIP joints together first to unload distal tendon drag
    print("  -> [STAGE 1/2] Extending all PIP & DIP joints together...")
    sync_write_motors({
        2: RIGHT_INDEX_PIP['extend'],   3: RIGHT_INDEX_DIP['extend'],
        6: RIGHT_MIDDLE_PIP['extend'],  7: RIGHT_MIDDLE_DIP['extend'],
        10: RIGHT_RING_PIP['extend'],   11: RIGHT_RING_DIP['extend'],
        14: RIGHT_PINKY_PIP['extend'],  15: RIGHT_PINKY_DIP['extend'],
        18: RIGHT_THUMB_PIP['extend'],  19: RIGHT_THUMB_DIP['extend']
    })
    time.sleep(0.9)

    # Stage 2: Return all 20 motors together to full straight neutral baseline
    print("  -> [STAGE 2/2] Returning all MCP joints together to Open Home...")
    set_all_right_open()
    time.sleep(1.5)

# ==============================================================================
# MAIN EXECUTION: WHOLE RIGHT HAND GRASP -> HOLD 10s -> OPEN
# ==============================================================================
try:
    print("\n==================================================================")
    print("   RIGHT HAND (IDs 0-19) - WHOLE HAND GRASP, 10s HOLD & OPEN      ")
    print("==================================================================")

    print("\n[1/3] Homing all 20 motors to Open Neutral...")
    set_all_right_open()
    time.sleep(2.0)

    print("\n[2/3] Closing ALL Right Hand fingers together and holding 10s...")
    close_and_hold_right_hand(HOLD_CLOSED_SECONDS)

    print("\n[3/3] Opening ALL Right Hand fingers together...")
    open_right_hand_together()

    print("\n--- Right Hand Grasp -> 10s Hold -> Open Cycle Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 0-19 and closing port...")
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")