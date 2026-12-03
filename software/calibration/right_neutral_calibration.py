import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION: RIGHT HAND ONLY (IDs 0-19)
# ==============================================================================
PREFERRED_PORT   = 'COM9'
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_POSITION = 132

FINGERS = {
    "INDEX":  [0, 1, 2, 3],
    "MIDDLE": [4, 5, 6, 7],
    "RING":   [8, 9, 10, 11],
    "PINKY":  [12, 13, 14, 15],
    "THUMB":  [16, 17, 18, 19]
}

ALL_RIGHT_MOTORS = [m_id for ids in FINGERS.values() for m_id in ids]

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
    choice = input("\nEnter COM port name (e.g. COM9): ").strip().upper()
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}"

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, 0)

def read_positions(motor_ids):
    return {m_id: packetHandler.read4ByteTxRx(portHandler, m_id, ADDR_PRESENT_POSITION)[0] for m_id in motor_ids}

cal_data = {}
ext_mode_needed = []

def check_ext_mode(motor_id, val):
    if (val > 4095 or val < 0) and motor_id not in ext_mode_needed:
        ext_mode_needed.append(motor_id)

try:
    print("\n" + "="*65)
    print("      RIGHT HAND 20-MOTOR CALIBRATION WIZARD (IDs 0-19)            ")
    print("="*65)

    input("[STEP 1/6] Position ALL FIVE RIGHT HAND FINGERS straight & open (Neutral) -> Press Enter...")
    neutral_all = read_positions(ALL_RIGHT_MOTORS)

    for step_idx, fname in enumerate(["INDEX", "MIDDLE", "RING", "PINKY"], start=2):
        ids = FINGERS[fname]
        print(f"\n[STEP {step_idx}/6] RIGHT HAND {fname} FINGER (IDs {ids[0]}-{ids[3]})")
        input(f"  1. Move ONLY the Right {fname} MCP base joint fully BACKWARD/FLEXED -> Press Enter...")
        mcp_bwd = read_positions([ids[0], ids[1]])
        input(f"  2. Bend ONLY the Right {fname} PIP joint (ID {ids[2]}) fully flexed -> Press Enter...")
        pip_flex = read_positions([ids[2]])[ids[2]]
        input(f"  3. Bend ONLY the Right {fname} DIP tip joint (ID {ids[3]}) fully flexed -> Press Enter...")
        dip_flex = read_positions([ids[3]])[ids[3]]

        n_a, n_b = neutral_all[ids[0]], neutral_all[ids[1]]
        b_a, b_b = mcp_bwd[ids[0]], mcp_bwd[ids[1]]
        n_pip, n_dip = neutral_all[ids[2]], neutral_all[ids[3]]

        for m_id, val in [(ids[0], n_a), (ids[0], b_a), (ids[1], n_b), (ids[1], b_b),
                          (ids[2], n_pip), (ids[2], pip_flex), (ids[3], n_dip), (ids[3], dip_flex)]:
            check_ext_mode(m_id, val)

        cal_data[fname] = {
            "mcp_neutral": (n_a, n_b), "mcp_bwd": (b_a, b_b),
            "pip": {"extend": n_pip, "flex": pip_flex},
            "dip": {"extend": n_dip, "flex": dip_flex}
        }

    t_ids = FINGERS["THUMB"]
    print(f"\n[STEP 6/6] RIGHT HAND THUMB (IDs {t_ids[0]}-{t_ids[3]})")
    input("  1. Move ONLY the Right Thumb MCP base joint fully FORWARD -> Press Enter...")
    t_fwd = read_positions([t_ids[0], t_ids[1]])
    input("  2. Move ONLY the Right Thumb MCP base joint fully BACKWARD -> Press Enter...")
    t_bwd = read_positions([t_ids[0], t_ids[1]])
    input(f"  3. Bend ONLY the Right Thumb PIP joint (ID {t_ids[2]}) fully flexed -> Press Enter...")
    t_pip = read_positions([t_ids[2]])[t_ids[2]]
    input(f"  4. Bend ONLY the Right Thumb DIP tip joint (ID {t_ids[3]}) fully flexed -> Press Enter...")
    t_dip = read_positions([t_ids[3]])[t_ids[3]]

    tn_a, tn_b = neutral_all[t_ids[0]], neutral_all[t_ids[1]]
    tf_a, tf_b = t_fwd[t_ids[0]], t_fwd[t_ids[1]]
    tb_a, tb_b = t_bwd[t_ids[0]], t_bwd[t_ids[1]]
    tn_pip, tn_dip = neutral_all[t_ids[2]], neutral_all[t_ids[3]]

    for m_id, val in [(t_ids[0], tn_a), (t_ids[0], tf_a), (t_ids[0], tb_a),
                      (t_ids[1], tn_b), (t_ids[1], tf_b), (t_ids[1], tb_b),
                      (t_ids[2], tn_pip), (t_ids[2], t_pip), (t_ids[3], tn_dip), (t_ids[3], t_dip)]:
        check_ext_mode(m_id, val)

    cal_data["THUMB"] = {
        "mcp_neutral": (tn_a, tn_b), "mcp_fwd": (tf_a, tf_b), "mcp_bwd": (tb_a, tb_b),
        "pip": {"extend": tn_pip, "flex": t_pip}, "dip": {"extend": tn_dip, "flex": t_dip}
    }

    print("\n" + "="*65)
    print("      RIGHT HAND CALIBRATION COMPLETE - PASTE OUTPUT BELOW       ")
    print("="*65 + "\n")
    for fname in ["INDEX", "MIDDLE", "RING", "PINKY"]:
        d = cal_data[fname]
        print(f"RIGHT_{fname}_MCP_NEUTRAL  = {d['mcp_neutral']}")
        print(f"RIGHT_{fname}_MCP_BACKWARD = {d['mcp_bwd']}")
        print(f"RIGHT_{fname}_PIP          = {d['pip']}")
        print(f"RIGHT_{fname}_DIP          = {d['dip']}\n")
    td = cal_data["THUMB"]
    print(f"RIGHT_THUMB_MCP_NEUTRAL  = {td['mcp_neutral']}")
    print(f"RIGHT_THUMB_MCP_FORWARD  = {td['mcp_fwd']}")
    print(f"RIGHT_THUMB_MCP_BACKWARD = {td['mcp_bwd']}")
    print(f"RIGHT_THUMB_PIP          = {td['pip']}")
    print(f"RIGHT_THUMB_DIP          = {td['dip']}\n")
    print(f"[MODE 4 REQUIRED (>4095 ticks)]: {ext_mode_needed if ext_mode_needed else 'None (All Mode 3)'}")
    print("="*65 + "\n")

finally:
    portHandler.closePort()