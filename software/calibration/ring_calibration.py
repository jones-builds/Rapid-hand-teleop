import sys
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION: SELECT "RIGHT" (IDs 8-11) OR "LEFT" (IDs 29-32)
# ==============================================================================
HAND = "RIGHT"   # Change to "LEFT" for Left Hand Ring Finger (IDs 29-32)

if HAND.upper() == "RIGHT":
    PREFERRED_PORT = 'COM9'
    RING_IDS = [8, 9, 10, 11]
    PREFIX = "RIGHT"
else:
    PREFERRED_PORT = 'COM10'
    RING_IDS = [29, 30, 31, 32]
    PREFIX = "LEFT"

BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0
ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_POSITION = 132

# Auto-detect or prompt for COM port
ports = [p.device for p in serial.tools.list_ports.comports()]
if PREFERRED_PORT in ports:
    DEVICENAME = PREFERRED_PORT
else:
    if not ports:
        print("[ERROR] No COM ports detected.")
        sys.exit(1)
    for i, p in enumerate(serial.tools.list_ports.comports(), 1):
        print(f"  {i}. {p.device} - {p.description}")
    c = input("Enter COM port (e.g. COM9): ").strip().upper()
    DEVICENAME = c if c.startswith("COM") else f"COM{c}"

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME}.")
    sys.exit(1)

def to_signed32(val):
    return val - 0x100000000 if val >= 0x80000000 else val

def read_ring():
    return {m: to_signed32(packetHandler.read4ByteTxRx(portHandler, m, ADDR_PRESENT_POSITION)[0]) for m in RING_IDS}

try:
    # Disable torque on Ring Finger motors only
    for m_id in RING_IDS:
        packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_TORQUE_ENABLE, 0)

    print(f"\n=== {PREFIX} RING FINGER CALIBRATION (IDs {RING_IDS[0]}-{RING_IDS[3]}) ===")

    input("\n[1/4] Hold Ring Finger STRAIGHT & OPEN (Neutral) -> Press Enter...")
    neutral = read_ring()

    input("[2/4] Move ONLY Ring MCP base joint fully BACKWARD/FLEXED -> Press Enter...")
    mcp_bwd = read_ring()

    input(f"[3/4] Bend ONLY Ring PIP joint (ID {RING_IDS[2]}) fully flexed -> Press Enter...")
    pip_flex = read_ring()[RING_IDS[2]]

    input(f"[4/4] Bend ONLY Ring DIP tip joint (ID {RING_IDS[3]}) fully flexed -> Press Enter...")
    dip_flex = read_ring()[RING_IDS[3]]

    print("\n" + "="*55)
    print(f"# {PREFIX.capitalize()} Ring Finger (IDs {RING_IDS[0]}-{RING_IDS[3]})")
    print(f"{PREFIX}_RING_MCP_NEUTRAL  = ({neutral[RING_IDS[0]]}, {neutral[RING_IDS[1]]})")
    print(f"{PREFIX}_RING_MCP_BACKWARD = ({mcp_bwd[RING_IDS[0]]}, {mcp_bwd[RING_IDS[1]]})")
    print(f"{PREFIX}_RING_PIP          = {{'extend': {neutral[RING_IDS[2]]}, 'flex': {pip_flex}}}")
    print(f"{PREFIX}_RING_DIP          = {{'extend': {neutral[RING_IDS[3]]}, 'flex': {dip_flex}}}")

    ext_ids = [m for m in RING_IDS if any(v < 0 or v > 4095 for v in [neutral[m], mcp_bwd[m], pip_flex, dip_flex])]
    if ext_ids:
        print(f"# [NOTE] Ensure Mode 4 is enabled on: {ext_ids}")
    print("="*55 + "\n")

finally:
    portHandler.closePort()
    