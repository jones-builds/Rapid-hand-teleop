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

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION    = 116
ADDR_PRESENT_POSITION = 132

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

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

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

# Ensure torque is OFF across all 20 motors for manual posing
for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)

# ==============================================================================
# HELPERS
# ==============================================================================
def read_all_20_motors():
    """Reads signed 32-bit encoder positions for Motors 0-19."""
    readings = {}
    for dxl_id in ALL_RIGHT_MOTORS:
        raw, res, err = packetHandler.read4ByteTxRx(portHandler, dxl_id, ADDR_PRESENT_POSITION)
        if res != COMM_SUCCESS or err != 0:
            print(f"[WARNING] Read issue on Motor ID {dxl_id}")
        signed_pos = raw - 0x100000000 if raw >= 0x80000000 else raw
        readings[dxl_id] = signed_pos
    return readings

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

# ==============================================================================
# GUIDED 2-POSE OBJECT CALIBRATION + LIVE 5-SECOND TEST
# ==============================================================================
try:
    print("\n=================================================================")
    print("    RIGHT HAND OBJECT-GRASP CALIBRATION (IDs 0-19, TORQUE OFF)   ")
    print("=================================================================")

    # STEP 1: Record Full Open Position
    input("\n[1/2] Spread all 5 fingers to FULL OPEN position, then press ENTER...")
    object_open_pose = read_all_20_motors()
    print("  -> Full Open Pose saved!")

    # STEP 2: Place Object & Record Closed Grasp Position
    input("\n[2/2] Place the OBJECT in palm, wrap ALL fingers + thumb around it, then press ENTER...")
    object_grasp_pose = read_all_20_motors()
    print("  -> Object Grasp Pose saved!")

    # Auto-detect motors requiring Extended Position Control Mode (Mode 4)
    mode4_motors = sorted([
        m_id for m_id in ALL_RIGHT_MOTORS
        if object_open_pose[m_id] < 0 or object_open_pose[m_id] > 4095
        or object_grasp_pose[m_id] < 0 or object_grasp_pose[m_id] > 4095
    ])

    # Print Copy-Paste Calibration Output immediately so data is never lost
    print("\n=================================================================")
    print("     OBJECT CALIBRATION COMPLETE - COPY BLOCK BELOW              ")
    print("=================================================================\n")
    print(f"OBJECT_OPEN_POSE  = {object_open_pose}\n")
    print(f"OBJECT_GRASP_POSE = {object_grasp_pose}\n")
    print(f"RIGHT_MODE4_MOTORS = {mode4_motors}")
    print("=================================================================\n")

    # Optional Live Verification Test
    test = input("Run a live 5-second grasp & release test with these recorded values? (y/n): ").strip().lower()
    if test == 'y':
        for dxl_id in ALL_RIGHT_MOTORS:
            mode = EXT_POSITION_MODE if dxl_id in mode4_motors else POSITION_CONTROL_MODE
            packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, mode)
            packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, 20)
            packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, 65)
            packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

        print("\n[TEST] Moving to FULL OPEN (place object in palm)...")
        sync_write_motors(object_open_pose)
        time.sleep(2.5)

        print("[TEST] Closing onto object for 5-second hold...")
        sync_write_motors(object_grasp_pose)
        for sec in range(5, 0, -1):
            print(f"       Holding... {sec}s")
            time.sleep(1.0)

        print("[TEST] Releasing back to FULL OPEN...")
        sync_write_motors(object_open_pose)
        time.sleep(1.8)

except KeyboardInterrupt:
    print("\n[WARNING] Calibration stopped by user.")

finally:
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")