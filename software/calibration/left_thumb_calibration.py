import sys
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION (LEFT THUMB ONLY: IDs 37-40)
# ==============================================================================
PREFERRED_PORT   = 'COM10'
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

THUMB_MOTORS = [37, 38, 39, 40]

ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_POSITION = 132
TORQUE_DISABLE        = 0

# ==============================================================================
# AUTO-DETECT / SELECT ACTIVE COM PORT
# ==============================================================================
available_ports = [p.device for p in serial.tools.list_ports.comports()]

if PREFERRED_PORT in available_ports:
    DEVICENAME = PREFERRED_PORT
else:
    if not available_ports:
        print("[ERROR] No COM ports detected! Check USB cable and power.")
        sys.exit(1)
    for idx, p in enumerate(serial.tools.list_ports.comports(), start=1):
        print(f"  {idx}. {p.device} - {p.description}")
    choice = input("\nEnter COM port name (e.g. COM9): ").strip().upper()
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}"

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

# Ensure torque is OFF so you can pose the thumb manually without resistance
for dxl_id in THUMB_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)

# ==============================================================================
# HELPER: READ SIGNED 32-BIT ENCODER POSITIONS
# ==============================================================================
def read_thumb():
    positions = {}
    for dxl_id in THUMB_MOTORS:
        raw, res, err = packetHandler.read4ByteTxRx(portHandler, dxl_id, ADDR_PRESENT_POSITION)
        if res != COMM_SUCCESS or err != 0:
            print(f"[WARNING] Read issue on Motor ID {dxl_id}")
        # Convert unsigned 32-bit value to signed integer
        signed_pos = raw - 0x100000000 if raw >= 0x80000000 else raw
        positions[dxl_id] = signed_pos
    return positions

# ==============================================================================
# GUIDED 5-STEP LEFT THUMB CALIBRATION
# ==============================================================================
try:
    print("\n=================================================================")
    print("         LEFT THUMB CALIBRATION ONLY (IDs 37-40, TORQUE OFF)     ")
    print("=================================================================")

    input("\n[1/5] Move Thumb to OPEN / NEUTRAL position, then press ENTER...")
    p_neutral = read_thumb()
    print(f"  Recorded: {p_neutral}")

    input("\n[2/5] Sweep Thumb MCP FORWARD across palm (opposition), then press ENTER...")
    p_forward = read_thumb()
    print(f"  Recorded: {p_forward}")

    input("\n[3/5] Sweep Thumb MCP BACKWARD / outward, then press ENTER...")
    p_backward = read_thumb()
    print(f"  Recorded: {p_backward}")

    input("\n[4/5] Curl Thumb PIP + DIP to MAX FLEXION (closed), then press ENTER...")
    p_flex = read_thumb()
    print(f"  Recorded: {p_flex}")

    input("\n[5/5] Straighten Thumb PIP + DIP to MAX EXTENSION (open), then press ENTER...")
    p_extend = read_thumb()
    print(f"  Recorded: {p_extend}")

    # Check if any recorded tick falls outside [0, 4095]
    all_vals = [
        p_neutral[37], p_neutral[38],
        p_forward[37], p_forward[38],
        p_backward[37], p_backward[38],
        p_extend[39], p_flex[39],
        p_extend[40], p_flex[40]
    ]
    needs_mode4 = [m for m in THUMB_MOTORS if any(
        v < 0 or v > 4095 for v in [p_neutral[m], p_forward[m], p_backward[m], p_flex[m], p_extend[m]]
    )]

    print("\n=================================================================")
    print("         LEFT THUMB CALIBRATION COMPLETE - PASTE OUTPUT          ")
    print("=================================================================\n")
    print("# Left Thumb Finger (IDs 37-40)")
    print(f"LEFT_THUMB_MCP_NEUTRAL  = ({p_neutral[37]}, {p_neutral[38]})")
    print(f"LEFT_THUMB_MCP_FORWARD  = ({p_forward[37]}, {p_forward[38]})")
    print(f"LEFT_THUMB_MCP_BACKWARD = ({p_backward[37]}, {p_backward[38]})")
    print(f"LEFT_THUMB_PIP          = {{'extend': {p_extend[39]}, 'flex': {p_flex[39]}}}")
    print(f"LEFT_THUMB_DIP          = {{'extend': {p_extend[40]}, 'flex': {p_flex[40]}}}")
    print(f"\n[THUMB MODE 4 REQUIRED (<0 or >4095)]: {needs_mode4}")
    print("=================================================================\n")

finally:
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")
