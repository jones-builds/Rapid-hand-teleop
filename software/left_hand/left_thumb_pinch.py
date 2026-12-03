import sys
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM10'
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

EXTENDED_MODE_MOTORS = [25, 30, 34, 37]

ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION    = 116
ADDR_PRESENT_POSITION = 132

TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

# Verified Open Neutral Positions (holds non-active fingers out of the way)
OPEN_NEUTRAL = {
    21: 933,  22: 733,  23: 1963, 24: 541,   # Index
    25: 3503, 26: 2661, 27: 2555, 28: 3496,  # Middle
    29: 1085, 30: 4020, 31: 2542, 32: 1559,  # Ring
    33: 1740, 34: 3856, 35: 2005, 36: 1533,  # Pinky
    37: 3695, 38: 2553, 39: 3008, 40: 1503,  # Thumb
}

FINGER_GROUPS = [
    ("Index",  LEFT_INDEX_MOTORS),
    ("Middle", LEFT_MIDDLE_MOTORS),
    ("Ring",   LEFT_RING_MOTORS),
    ("Pinky",  LEFT_PINKY_MOTORS),
]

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

# Initialize modes and smooth speed
for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, 20)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, 60)

# ==============================================================================
# HELPERS
# ==============================================================================
def prepare_for_pinch(active_finger_ids):
    """
    Holds non-active fingers open under torque so they don't get in the way,
    and disables torque ONLY on the active finger + thumb so you can pose them.
    """
    free_ids = set(active_finger_ids + LEFT_THUMB_MOTORS)
    for dxl_id in ALL_LEFT_MOTORS:
        if dxl_id in free_ids:
            packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
        else:
            packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)
            packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_GOAL_POSITION, OPEN_NEUTRAL[dxl_id] & 0xFFFFFFFF)

def read_motors(motor_ids):
    readings = {}
    for dxl_id in motor_ids:
        raw, res, err = packetHandler.read4ByteTxRx(portHandler, dxl_id, ADDR_PRESENT_POSITION)
        if res != COMM_SUCCESS or err != 0:
            print(f"[WARNING] Read issue on Motor ID {dxl_id}")
        signed_pos = raw - 0x100000000 if raw >= 0x80000000 else raw
        readings[dxl_id] = signed_pos
    return readings

# ==============================================================================
# GUIDED 4-STEP TIP-PINCH CALIBRATION
# ==============================================================================
recorded_pinches = {}
extra_mode4_needed = set(EXTENDED_MODE_MOTORS)

try:
    print("\n=================================================================")
    print("    LEFT HAND FINGERTIP-TO-THUMB CALIBRATION (IDs 21-40)         ")
    print("=================================================================")
    print("Non-active fingers stay held open; active finger + thumb are limp.")

    for step, (name, f_ids) in enumerate(FINGER_GROUPS, start=1):
        prepare_for_pinch(f_ids)
        input(f"\n[{step}/4] Pose {name.upper()} TIP touching THUMB TIP, then press ENTER...")
        snap = read_motors(f_ids + LEFT_THUMB_MOTORS)
        recorded_pinches[name] = snap
        print(f"  Recorded {name} + Thumb: {snap}")

        for m_id, val in snap.items():
            if val < 0 or val > 4095:
                extra_mode4_needed.add(m_id)

    print("\n=================================================================")
    print("      TIP-PINCH CALIBRATION COMPLETE - PASTE THIS OUTPUT         ")
    print("=================================================================\n")
    print("LEFT_TIP_PINCHES = {")
    for name, snap in recorded_pinches.items():
        print(f"    '{name}': {snap},")
    print("}")
    print(f"\n[MODE 4 REQUIRED (<0 or >4095)]: {sorted(extra_mode4_needed)}")
    print("=================================================================\n")

except KeyboardInterrupt:
    print("\n[WARNING] Calibration cancelled by user.")

finally:
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")