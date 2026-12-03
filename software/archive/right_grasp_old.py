import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (RIGHT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM9'   # Auto-prompts with port menu if not found
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

RIGHT_INDEX_MOTORS  = [0, 1, 2, 3]
RIGHT_MIDDLE_MOTORS = [4, 5, 6, 7]
RIGHT_RING_MOTORS   = [8, 9, 10, 11]
RIGHT_PINKY_MOTORS  = [12, 13, 14, 15]
RIGHT_THUMB_MOTORS  = [16, 17, 18, 19]

ALL_RIGHT_MOTORS = (
    RIGHT_INDEX_MOTORS + RIGHT_MIDDLE_MOTORS +
    RIGHT_RING_MOTORS + RIGHT_PINKY_MOTORS + RIGHT_THUMB_MOTORS
)

# Motors exceeding [0, 4095] requiring Extended Position Control Mode (Mode 4)
RIGHT_MODE4_MOTORS = [0, 3, 7, 13, 15, 16]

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

SLOW_VELOCITY = 65     # Controlled approach speed for object contact
SMOOTH_ACCEL  = 20     # Soft S-curve acceleration

# Grasp Parameters
HOLD_SECONDS  = 5.0    # Hold duration in seconds
GRIP_FIRMNESS = 1.03   # 1.00 = exact recorded pose, 1.03 = +3% active squeeze preload

# ==============================================================================
# CALIBRATED RIGHT HAND OBJECT POSES (IDs 0-19)
# ==============================================================================
OBJECT_OPEN_POSE = {
    0: 19,    1: 2238,  2: 1510,  3: 3481,   # Index
    4: 1589,  5: 1378,  6: 2578,  7: 3505,   # Middle
    8: 1500,  9: 1475,  10: 2549, 11: 503,   # Ring
    12: 3910, 13: 856,  14: 529,  15: 3555,  # Pinky
    16: 288,  17: 2824, 18: 1457, 19: 2657,  # Thumb
}

OBJECT_GRASP_POSE = {
    0: -997,  1: 1145,  2: 2336,  3: 4320,   # Index
    4: 458,   5: 395,   6: 3373,  7: 4231,   # Middle
    8: 426,   9: 389,   10: 3391, 11: 1112,  # Ring
    12: 2874, 13: -173, 14: 1566, 15: 4211,  # Pinky
    16: -562, 17: 1950, 18: 604,  19: 2084,  # Thumb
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

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in RIGHT_MODE4_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# HELPERS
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
    return int(round(a + t * (b - a)))

def execute_object_grasp(hold_sec=HOLD_SECONDS, firmness=GRIP_FIRMNESS):
    # Compute active grasp target with firmness preload
    firm_grasp = {
        m_id: lerp(OBJECT_OPEN_POSE[m_id], OBJECT_GRASP_POSE[m_id], firmness)
        for m_id in ALL_RIGHT_MOTORS
    }

    mcp_and_thumb_ids = [0, 1, 4, 5, 8, 9, 12, 13, 16, 17]
    pip_and_dip_ids   = [2, 3, 6, 7, 10, 11, 14, 15, 18, 19]

    # Step 1: Open wide to receive object
    print("\n[1/4] Moving to FULL OPEN (place object in palm)...")
    sync_write_motors(OBJECT_OPEN_POSE)
    time.sleep(2.5)

    # Step 2: Wrap MCP knuckles & Thumb opposition around the object first
    print("[2/4] Pre-shaping MCP knuckles & Thumb around object...")
    sync_write_motors({m_id: firm_grasp[m_id] for m_id in mcp_and_thumb_ids})
    time.sleep(0.85)

    # Step 3: Curl PIP & DIP joints to lock grip
    print("[3/4] Closing fingers onto object...")
    sync_write_motors({m_id: firm_grasp[m_id] for m_id in pip_and_dip_ids})

    for sec in range(int(hold_sec), 0, -1):
        print(f"      Holding object... {sec}s remaining")
        time.sleep(1.0)

    # Step 4: Release fingertips (PIP & DIP) first, then open MCP & Thumb
    print("[4/4] Releasing object cleanly...")
    sync_write_motors({m_id: OBJECT_OPEN_POSE[m_id] for m_id in pip_and_dip_ids})
    time.sleep(0.8)

    sync_write_motors(OBJECT_OPEN_POSE)
    time.sleep(1.5)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("    RIGHT HAND (IDs 0-19) - CALIBRATED OBJECT GRASP & 5s HOLD     ")
    print("==================================================================")

    execute_object_grasp(hold_sec=HOLD_SECONDS, firmness=GRIP_FIRMNESS)

    print("\n--- Object Grasp & Release Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 0-19 and closing port...")
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")