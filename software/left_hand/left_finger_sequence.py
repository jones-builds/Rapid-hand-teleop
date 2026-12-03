import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM10'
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

EXTENDED_MODE_MOTORS = [25, 28, 29]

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

SLOW_VELOCITY = 56
SMOOTH_ACCEL  = 20

# ==============================================================================
# STRONG DIFFERENTIAL SIDE-LEAN COMPENSATION (INDEX MCP: MOTORS 21 & 22)
# ==============================================================================
# Motor 21 pulls aggressively (-550 ticks) to take up full mechanical slack,
# while Motor 22 stops +250 ticks short of full unwind so both tendons stay
# taut in antagonistic balance and hold the Index finger dead-center.
#
# NOTE: If it leans EVEN MORE to the SAME side as before, flip BOTH signs:
#       INDEX_MCP_21_TRIM = +550  and  INDEX_MCP_22_TRIM = -250
INDEX_MCP_21_TRIM = -550
INDEX_MCP_22_TRIM = +250

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Left Index Finger (IDs 21-24) - Antagonistic Centering Applied
LEFT_INDEX_MCP_NEUTRAL  = (2131 + INDEX_MCP_21_TRIM, 1384 + INDEX_MCP_22_TRIM)
LEFT_INDEX_MCP_BACKWARD = (2200 + int(INDEX_MCP_21_TRIM * 0.5), 3269)
LEFT_INDEX_PIP          = {'extend': 2019, 'flex': 2950}
LEFT_INDEX_DIP          = {'extend': 452,  'flex': 1255}

# 2. Left Middle Finger (IDs 25-28)
LEFT_MIDDLE_MCP_NEUTRAL  = (3444, 2678)
LEFT_MIDDLE_MCP_BACKWARD = (4368, 3672)
LEFT_MIDDLE_PIP          = {'extend': 2526, 'flex': 3427}
LEFT_MIDDLE_DIP          = {'extend': 3477, 'flex': 4361}

# 3. Left Ring Finger (IDs 29-32)
LEFT_RING_MCP_NEUTRAL  = (3571, 1980)
LEFT_RING_MCP_BACKWARD = (4507, 3061)
LEFT_RING_PIP          = {'extend': 2571, 'flex': 3478}
LEFT_RING_DIP          = {'extend': 1479, 'flex': 2193}

# 4. Left Pinky Finger (IDs 33-36)
LEFT_PINKY_MCP_NEUTRAL  = (774, 238)
LEFT_PINKY_MCP_BACKWARD = (1558, 1206)
LEFT_PINKY_PIP          = {'extend': 1945, 'flex': 3000}
LEFT_PINKY_DIP          = {'extend': 1496, 'flex': 2060}

# 5. Left Thumb Finger (IDs 37-40)
LEFT_THUMB_MCP_NEUTRAL  = (1999, 690)
LEFT_THUMB_MCP_FORWARD  = (2006, 1125)
LEFT_THUMB_MCP_BACKWARD = (1998, 527)
LEFT_THUMB_PIP          = {'extend': 3197, 'flex': 2061}
LEFT_THUMB_DIP          = {'extend': 1565, 'flex': 543}

# ==============================================================================
# AUTO-DETECT / SELECT ACTIVE COM PORT
# ==============================================================================
available_ports = [p.device for p in serial.tools.list_ports.comports()]

if PREFERRED_PORT in available_ports:
    DEVICENAME = PREFERRED_PORT
else:
    print(f"\n[WARNING] Preferred port '{PREFERRED_PORT}' not found.")
    if not available_ports:
        print("[ERROR] No serial/USB COM ports detected!")
        sys.exit(1)
    for idx, p in enumerate(serial.tools.list_ports.comports(), start=1):
        print(f"  {idx}. {p.device} - {p.description}")
    choice = input("\nEnter COM port name (e.g. COM10): ").strip().upper()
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
# HELPER FUNCTIONS
# ==============================================================================
def sync_write_motors(targets):
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos)
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def set_left_hand_home():
    """Homes all 20 motors with antagonistic centering applied to Index MCP."""
    print("\n[HOMING] Resetting all 20 motors on Left Hand (Straight Open Baseline)...")
    home_payload = {
        21: LEFT_INDEX_MCP_NEUTRAL[0],  22: LEFT_INDEX_MCP_NEUTRAL[1],
        23: LEFT_INDEX_PIP['extend'],   24: LEFT_INDEX_DIP['extend'],
        25: LEFT_MIDDLE_MCP_NEUTRAL[0], 26: LEFT_MIDDLE_MCP_NEUTRAL[1],
        27: LEFT_MIDDLE_PIP['extend'],  28: LEFT_MIDDLE_DIP['extend'],
        29: LEFT_RING_MCP_NEUTRAL[0],   30: LEFT_RING_MCP_NEUTRAL[1],
        31: LEFT_RING_PIP['extend'],    32: LEFT_RING_DIP['extend'],
        33: LEFT_PINKY_MCP_NEUTRAL[0],  34: LEFT_PINKY_MCP_NEUTRAL[1],
        35: LEFT_PINKY_PIP['extend'],   36: LEFT_PINKY_DIP['extend'],
        37: LEFT_THUMB_MCP_NEUTRAL[0],  38: LEFT_THUMB_MCP_NEUTRAL[1],
        39: LEFT_THUMB_PIP['extend'],   40: LEFT_THUMB_DIP['extend']
    }
    sync_write_motors(home_payload)

# ==============================================================================
# FINGER MOTION ROUTINES
# ==============================================================================
def move_index_compensated():
    """
    Strong Antagonistic Index Sequence (IDs 21-24):
    - Unloads PIP & DIP before MCP moves so distal tendons don't pull MCP off-axis.
    - Drives Motor 21 to its pre-tensioned target FIRST, then brings Motor 22
      up to its taut stop point so the finger snaps back dead-center.
    """
    print("\n--- [ROUTINE] Left Index Finger (IDs 21-24) [STRONG CENTERING] ---")

    print("  -> [Left Index] Moving MCP Joint Backward/Flexed...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0], 22: LEFT_INDEX_MCP_BACKWARD[1],
        23: LEFT_INDEX_PIP['extend'],   24: LEFT_INDEX_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Left Index] Flexing PIP Joint (ID 23)...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0], 22: LEFT_INDEX_MCP_BACKWARD[1],
        23: LEFT_INDEX_PIP['flex'],     24: LEFT_INDEX_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Left Index] Flexing DIP Tip Joint (ID 24)...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0], 22: LEFT_INDEX_MCP_BACKWARD[1],
        23: LEFT_INDEX_PIP['flex'],     24: LEFT_INDEX_DIP['flex']
    })
    time.sleep(1.2)

    # Step A: Extend PIP & DIP completely first to eliminate side-drag
    print("  -> [Left Index] Extending PIP & DIP first to unload MCP...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0], 22: LEFT_INDEX_MCP_BACKWARD[1],
        23: LEFT_INDEX_PIP['extend'],   24: LEFT_INDEX_DIP['extend']
    })
    time.sleep(0.9)

    # Step B: Pull Motor 21 ALL THE WAY to its pre-tensioned neutral FIRST
    print(f"  -> [Left Index] Pulling Motor 21 to {LEFT_INDEX_MCP_NEUTRAL[0]} first...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_NEUTRAL[0],
        22: LEFT_INDEX_MCP_BACKWARD[1]
    })
    time.sleep(0.6)

    # Step C: Now release Motor 22 smoothly to its taut neutral stop
    print(f"  -> [Left Index] Releasing Motor 22 to taut neutral {LEFT_INDEX_MCP_NEUTRAL[1]}...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_NEUTRAL[0], 22: LEFT_INDEX_MCP_NEUTRAL[1],
        23: LEFT_INDEX_PIP['extend'],  24: LEFT_INDEX_DIP['extend']
    })
    time.sleep(1.3)

def move_finger_sequence(name, ids, mcp_neutral, mcp_bwd, pip_range, dip_range):
    """Standard continuous flex sequence for Middle, Ring, and Pinky."""
    print(f"\n--- [ROUTINE] Left {name} Finger (IDs {ids[0]}-{ids[3]}) ---")

    print(f"  -> [Left {name}] Moving MCP Joint Backward/Flexed...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['extend'], ids[3]: dip_range['extend']
    })
    time.sleep(1.2)

    print(f"  -> [Left {name}] Flexing PIP Joint (ID {ids[2]})...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['flex'], ids[3]: dip_range['extend']
    })
    time.sleep(1.2)

    print(f"  -> [Left {name}] Flexing DIP Tip Joint (ID {ids[3]})...")
    sync_write_motors({
        ids[0]: mcp_bwd[0], ids[1]: mcp_bwd[1],
        ids[2]: pip_range['flex'], ids[3]: dip_range['flex']
    })
    time.sleep(1.2)

    print(f"  -> [Left {name}] Returning all joints back to Extended Neutral...")
    sync_write_motors({
        ids[0]: mcp_neutral[0], ids[1]: mcp_neutral[1],
        ids[2]: pip_range['extend'], ids[3]: dip_range['extend']
    })
    time.sleep(1.5)

def move_left_thumb_sequence():
    """Executes Left Thumb routine (IDs 37-40)."""
    print("\n--- [ROUTINE] Left Thumb Finger (IDs 37-40) ---")

    print("  -> [Left Thumb] MCP Forward Sweep...")
    sync_write_motors({
        37: LEFT_THUMB_MCP_FORWARD[0], 38: LEFT_THUMB_MCP_FORWARD[1],
        39: LEFT_THUMB_PIP['extend'],  40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Left Thumb] MCP Backward Sweep...")
    sync_write_motors({
        37: LEFT_THUMB_MCP_BACKWARD[0], 38: LEFT_THUMB_MCP_BACKWARD[1],
        39: LEFT_THUMB_PIP['extend'],   40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Left Thumb] MCP Neutral & Flexing PIP (ID 39)...")
    sync_write_motors({
        37: LEFT_THUMB_MCP_NEUTRAL[0], 38: LEFT_THUMB_MCP_NEUTRAL[1],
        39: LEFT_THUMB_PIP['flex'],    40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(1.2)

    print("  -> [Left Thumb] Flexing DIP Tip Joint (ID 40)...")
    sync_write_motors({
        37: LEFT_THUMB_MCP_NEUTRAL[0], 38: LEFT_THUMB_MCP_NEUTRAL[1],
        39: LEFT_THUMB_PIP['flex'],    40: LEFT_THUMB_DIP['flex']
    })
    time.sleep(1.2)

    print("  -> [Left Thumb] Returning Thumb to Extended Start Pose...")
    sync_write_motors({
        37: LEFT_THUMB_MCP_NEUTRAL[0], 38: LEFT_THUMB_MCP_NEUTRAL[1],
        39: LEFT_THUMB_PIP['extend'],  40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(1.5)

# ==============================================================================
# MAIN MASTER CONTROL EXECUTION (LEFT HAND)
# ==============================================================================
try:
    print("\n==================================================================")
    print("   RAPID-HAND MASTER CONTROL SUITE - LEFT HAND (MOTORS 21-40)     ")
    print("==================================================================")

    set_left_hand_home()
    time.sleep(3.0)

    # Sequence 1: Strong Centered Left Index Finger (IDs 21 - 24)
    move_index_compensated()

    # Sequence 2: Left Middle Finger (IDs 25 - 28)
    move_finger_sequence(
        "Middle", LEFT_MIDDLE_MOTORS,
        LEFT_MIDDLE_MCP_NEUTRAL, LEFT_MIDDLE_MCP_BACKWARD,
        LEFT_MIDDLE_PIP, LEFT_MIDDLE_DIP
    )

    # Sequence 3: Left Ring Finger (IDs 29 - 32)
    move_finger_sequence(
        "Ring", LEFT_RING_MOTORS,
        LEFT_RING_MCP_NEUTRAL, LEFT_RING_MCP_BACKWARD,
        LEFT_RING_PIP, LEFT_RING_DIP
    )

    # Sequence 4: Left Pinky Finger (IDs 33 - 36)
    move_finger_sequence(
        "Pinky", LEFT_PINKY_MOTORS,
        LEFT_PINKY_MCP_NEUTRAL, LEFT_PINKY_MCP_BACKWARD,
        LEFT_PINKY_PIP, LEFT_PINKY_DIP
    )

    # Sequence 5: Left Thumb Finger (IDs 37 - 40)
    move_left_thumb_sequence()

    set_left_hand_home()
    time.sleep(3.0)

    print("\n--- Left Hand Master Routine Completed Successfully ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nSafely disabling torque on all 20 motors of Left Hand and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")