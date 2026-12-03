import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION: LEFT HAND ONLY (IDs 21-40)
# ==============================================================================
PREFERRED_PORT   = 'COM9'  # Will auto-prompt if this port isn't found
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

# Control Table Addresses (Protocol 2.0)
ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_POSITION = 132

# Left Hand Motor ID Mapping (IDs 21-40)
FINGERS = {
    "INDEX":  [21, 22, 23, 24],
    "MIDDLE": [25, 26, 27, 28],
    "RING":   [29, 30, 31, 32],
    "PINKY":  [33, 34, 35, 36],
    "THUMB":  [37, 38, 39, 40]
}

ALL_LEFT_MOTORS = [m_id for ids in FINGERS.values() for m_id in ids]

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
    choice = input("\nEnter the COM port name to use (e.g. COM10): ").strip().upper()
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}"

# Initialize SDK Handlers
portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

try:
    if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
        print(f"[ERROR] Failed to initialize {DEVICENAME} at {BAUDRATE} bps.")
        sys.exit(1)
except Exception as e:
    print(f"[ERROR] Could not open {DEVICENAME}: {e}")
    print("Make sure Dynamixel Wizard is closed so it isn't locking the port.")
    sys.exit(1)

# Disable torque on all 20 Left Hand motors so joints move freely by hand
print(f"\nConnected to {DEVICENAME}. Disabling torque across Left Hand motors (IDs 21-40)...")
missing_motors = []
for dxl_id in ALL_LEFT_MOTORS:
    comm_res, _ = packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 0)
    if comm_res != COMM_SUCCESS:
        missing_motors.append(dxl_id)

if missing_motors:
    print(f"[WARNING] Could not communicate with Motor IDs: {missing_motors}")
    cont = input("Continue anyway? (y/n): ").strip().lower()
    if cont != 'y':
        portHandler.closePort()
        sys.exit(0)

def read_positions(motor_ids):
    """Reads present encoder ticks for a list of motor IDs."""
    readings = {}
    for m_id in motor_ids:
        pos, _, _ = packetHandler.read4ByteTxRx(portHandler, m_id, ADDR_PRESENT_POSITION)
        readings[m_id] = pos
    return readings

cal_data = {}
ext_mode_needed = []

def check_ext_mode(motor_id, val):
    """Flags motors whose calibration values exceed standard 12-bit 4095 limits."""
    if val > 4095 or val < 0:
        if motor_id not in ext_mode_needed:
            ext_mode_needed.append(motor_id)

# ==============================================================================
# INTERACTIVE LEFT HAND CALIBRATION WIZARD (IDs 21-40)
# ==============================================================================
try:
    print("\n" + "="*65)
    print("      LEFT HAND 20-MOTOR CALIBRATION WIZARD (IDs 21-40)           ")
    print("="*65)
    print("All Left Hand motors are torque-free. Move each joint gently.\n")

    # 1. GLOBAL NEUTRAL / STRAIGHT OPEN POSE
    input("[STEP 1/6] Position ALL FIVE LEFT HAND FINGERS straight & open (Neutral) -> Press Enter...")
    neutral_all = read_positions(ALL_LEFT_MOTORS)
    print("  -> Recorded Left Hand baseline neutral ticks.\n")

    # 2. CALIBRATE FOUR MAIN FINGERS (INDEX, MIDDLE, RING, PINKY)
    for step_idx, fname in enumerate(["INDEX", "MIDDLE", "RING", "PINKY"], start=2):
        ids = FINGERS[fname]
        print("-" * 65)
        print(f"[STEP {step_idx}/6] LEFT HAND {fname} FINGER (IDs {ids[0]}-{ids[3]})")
        print("-" * 65)

        input(f"  1. Move ONLY the Left {fname} MCP base joint fully BACKWARD/FLEXED -> Press Enter...")
        mcp_bwd = read_positions([ids[0], ids[1]])

        input(f"  2. Bend ONLY the Left {fname} PIP middle joint (ID {ids[2]}) fully flexed -> Press Enter...")
        pip_flex = read_positions([ids[2]])[ids[2]]

        input(f"  3. Bend ONLY the Left {fname} DIP tip joint (ID {ids[3]}) fully flexed -> Press Enter...")
        dip_flex = read_positions([ids[3]])[ids[3]]

        n_mcp_a, n_mcp_b = neutral_all[ids[0]], neutral_all[ids[1]]
        b_mcp_a, b_mcp_b = mcp_bwd[ids[0]], mcp_bwd[ids[1]]
        n_pip, n_dip     = neutral_all[ids[2]], neutral_all[ids[3]]

        for m_id, val in [(ids[0], n_mcp_a), (ids[0], b_mcp_a), (ids[1], n_mcp_b), (ids[1], b_mcp_b),
                          (ids[2], n_pip), (ids[2], pip_flex), (ids[3], n_dip), (ids[3], dip_flex)]:
            check_ext_mode(m_id, val)

        cal_data[fname] = {
            "mcp_neutral": (n_mcp_a, n_mcp_b),
            "mcp_bwd":     (b_mcp_a, b_mcp_b),
            "pip":         {"extend": n_pip, "flex": pip_flex},
            "dip":         {"extend": n_dip, "flex": dip_flex}
        }
        print(f"  [OK] Left {fname} recorded! (PIP delta: {abs(pip_flex - n_pip)} | DIP delta: {abs(dip_flex - n_dip)})\n")

    # 3. CALIBRATE LEFT THUMB (IDs 37-40)
    t_ids = FINGERS["THUMB"]
    print("-" * 65)
    print(f"[STEP 6/6] LEFT HAND THUMB (IDs {t_ids[0]}-{t_ids[3]})")
    print("-" * 65)

    input(f"  1. Move ONLY the Left Thumb MCP base joint fully FORWARD -> Press Enter...")
    t_mcp_fwd = read_positions([t_ids[0], t_ids[1]])

    input(f"  2. Move ONLY the Left Thumb MCP base joint fully BACKWARD -> Press Enter...")
    t_mcp_bwd = read_positions([t_ids[0], t_ids[1]])

    input(f"  3. Bend ONLY the Left Thumb PIP joint (ID {t_ids[2]}) fully flexed -> Press Enter...")
    t_pip_flex = read_positions([t_ids[2]])[t_ids[2]]

    input(f"  4. Bend ONLY the Left Thumb DIP tip joint (ID {t_ids[3]}) fully flexed -> Press Enter...")
    t_dip_flex = read_positions([t_ids[3]])[t_ids[3]]

    tn_a, tn_b = neutral_all[t_ids[0]], neutral_all[t_ids[1]]
    tf_a, tf_b = t_mcp_fwd[t_ids[0]], t_mcp_fwd[t_ids[1]]
    tb_a, tb_b = t_mcp_bwd[t_ids[0]], t_mcp_bwd[t_ids[1]]
    tn_pip, tn_dip = neutral_all[t_ids[2]], neutral_all[t_ids[3]]

    for m_id, val in [(t_ids[0], tn_a), (t_ids[0], tf_a), (t_ids[0], tb_a),
                      (t_ids[1], tn_b), (t_ids[1], tf_b), (t_ids[1], tb_b),
                      (t_ids[2], tn_pip), (t_ids[2], t_pip_flex),
                      (t_ids[3], tn_dip), (t_ids[3], t_dip_flex)]:
        check_ext_mode(m_id, val)

    cal_data["THUMB"] = {
        "mcp_neutral": (tn_a, tn_b),
        "mcp_fwd":     (tf_a, tf_b),
        "mcp_bwd":     (tb_a, tb_b),
        "pip":         {"extend": tn_pip, "flex": t_pip_flex},
        "dip":         {"extend": tn_dip, "flex": t_dip_flex}
    }
    print(f"  [OK] Left THUMB recorded! (PIP delta: {abs(t_pip_flex - tn_pip)} | DIP delta: {abs(t_dip_flex - tn_dip)})\n")

    # ==============================================================================
    # PRINT COPY-PASTE CONFIGURATION BLOCK
    # ==============================================================================
    print("\n" + "="*65)
    print("      LEFT HAND CALIBRATION COMPLETE - COPY BLOCK BELOW          ")
    print("="*65 + "\n")

    for fname in ["INDEX", "MIDDLE", "RING", "PINKY"]:
        d = cal_data[fname]
        print(f"# Left {fname.capitalize()} Finger (IDs {FINGERS[fname][0]}-{FINGERS[fname][3]})")
        print(f"LEFT_{fname}_MCP_NEUTRAL  = {d['mcp_neutral']}")
        print(f"LEFT_{fname}_MCP_BACKWARD = {d['mcp_bwd']}")
        print(f"LEFT_{fname}_PIP          = {d['pip']}")
        print(f"LEFT_{fname}_DIP          = {d['dip']}\n")

    td = cal_data["THUMB"]
    print(f"# Left Thumb Finger (IDs {FINGERS['THUMB'][0]}-{FINGERS['THUMB'][3]})")
    print(f"LEFT_THUMB_MCP_NEUTRAL  = {td['mcp_neutral']}")
    print(f"LEFT_THUMB_MCP_FORWARD  = {td['mcp_fwd']}")
    print(f"LEFT_THUMB_MCP_BACKWARD = {td['mcp_bwd']}")
    print(f"LEFT_THUMB_PIP          = {td['pip']}")
    print(f"LEFT_THUMB_DIP          = {td['dip']}\n")

    print("-" * 65)
    if ext_mode_needed:
        print(f"[IMPORTANT] Left Hand motors exceeding 4095 ticks (Require Mode 4): {ext_mode_needed}")
    else:
        print("[OK] All Left Hand motors are within standard 0-4095 range (Mode 3).")
    print("=" * 65 + "\n")

except KeyboardInterrupt:
    print("\nCalibration aborted by user.")

finally:
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")