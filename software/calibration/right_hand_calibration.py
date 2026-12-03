import sys
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (RIGHT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM9'   # Auto-prompts with port menu if not found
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

# Control Table Addresses (Protocol 2.0)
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

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

# Disable torque across all 20 motors so you can move every joint freely by hand
for dxl_id in ALL_RIGHT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)

# ==============================================================================
# HELPER FUNCTIONS
# ==============================================================================
def read_motors(motor_ids):
    """Reads signed 32-bit encoder positions (handles negative & >4095 ticks)."""
    readings = {}
    for dxl_id in motor_ids:
        raw, res, err = packetHandler.read4ByteTxRx(portHandler, dxl_id, ADDR_PRESENT_POSITION)
        if res != COMM_SUCCESS or err != 0:
            print(f"[WARNING] Communication/status issue reading Motor ID {dxl_id}")
        signed_pos = raw - 0x100000000 if raw >= 0x80000000 else raw
        readings[dxl_id] = signed_pos
    return readings

def calibrate_standard_finger(name, ids):
    """Guides calibration for Index, Middle, Ring, or Pinky (4 motors)."""
    m_a, m_b, m_pip, m_dip = ids
    print(f"\n--- CALIBRATING RIGHT {name.upper()} FINGER (IDs {m_a}-{m_dip}) ---")

    input(f"  [1/4] Pose {name} in STRAIGHT OPEN / NEUTRAL, then press ENTER...")
    p_neutral = read_motors(ids)

    input(f"  [2/4] Flex {name} MCP knuckle BACKWARD/CLOSED (keep PIP/DIP straight), then press ENTER...")
    p_mcp_back = read_motors([m_a, m_b])

    input(f"  [3/4] Curl {name} PIP + DIP to MAX FLEXION (closed fist), then press ENTER...")
    p_flex = read_motors([m_pip, m_dip])

    input(f"  [4/4] Straighten {name} PIP + DIP to MAX EXTENSION (open), then press ENTER...")
    p_extend = read_motors([m_pip, m_dip])

    return {
        "mcp_neutral":  (p_neutral[m_a], p_neutral[m_b]),
        "mcp_backward": (p_mcp_back[m_a], p_mcp_back[m_b]),
        "pip":          {"extend": p_extend[m_pip], "flex": p_flex[m_pip]},
        "dip":          {"extend": p_extend[m_dip], "flex": p_flex[m_dip]},
    }

def calibrate_thumb(ids):
    """Guides 5-pose calibration for Right Thumb (IDs 16-19)."""
    m_a, m_b, m_pip, m_dip = ids
    print(f"\n--- CALIBRATING RIGHT THUMB (IDs {m_a}-{m_dip}) ---")

    input("  [1/5] Pose Thumb in OPEN / NEUTRAL resting position, then press ENTER...")
    p_neutral = read_motors(ids)

    input("  [2/5] Sweep Thumb MCP FORWARD across palm (opposition), then press ENTER...")
    p_forward = read_motors([m_a, m_b])

    input("  [3/5] Sweep Thumb MCP BACKWARD / outward (thumbs-up flare), then press ENTER...")
    p_backward = read_motors([m_a, m_b])

    input("  [4/5] Curl Thumb PIP + DIP to MAX FLEXION (closed), then press ENTER...")
    p_flex = read_motors([m_pip, m_dip])

    input("  [5/5] Straighten Thumb PIP + DIP to MAX EXTENSION (open), then press ENTER...")
    p_extend = read_motors([m_pip, m_dip])

    return {
        "mcp_neutral":  (p_neutral[m_a], p_neutral[m_b]),
        "mcp_forward":  (p_forward[m_a], p_forward[m_b]),
        "mcp_backward": (p_backward[m_a], p_backward[m_b]),
        "pip":          {"extend": p_extend[m_pip], "flex": p_flex[m_pip]},
        "dip":          {"extend": p_extend[m_dip], "flex": p_flex[m_dip]},
    }

# ==============================================================================
# MAIN GUIDED CALIBRATION WORKFLOW
# ==============================================================================
try:
    print("\n=================================================================")
    print("      RIGHT HAND MASTER CALIBRATION (IDs 0-19, TORQUE OFF)       ")
    print("=================================================================")

    cal_data = {}
    finger_specs = [
        ("Index",  RIGHT_INDEX_MOTORS),
        ("Middle", RIGHT_MIDDLE_MOTORS),
        ("Ring",   RIGHT_RING_MOTORS),
        ("Pinky",  RIGHT_PINKY_MOTORS),
    ]

    # PART 1: Standard joint range calibration
    for name, ids in finger_specs:
        cal_data[name] = calibrate_standard_finger(name, ids)

    cal_data["Thumb"] = calibrate_thumb(RIGHT_THUMB_MOTORS)

    # Build Open Neutral map from Part 1 to hold non-active fingers during Part 2
    open_neutral = {}
    for name, ids in finger_specs:
        d = cal_data[name]
        open_neutral[ids[0]] = d["mcp_neutral"][0]
        open_neutral[ids[1]] = d["mcp_neutral"][1]
        open_neutral[ids[2]] = d["pip"]["extend"]
        open_neutral[ids[3]] = d["dip"]["extend"]

    t = cal_data["Thumb"]
    open_neutral[16] = t["mcp_neutral"][0]
    open_neutral[17] = t["mcp_neutral"][1]
    open_neutral[18] = t["pip"]["extend"]
    open_neutral[19] = t["dip"]["extend"]

    # Determine initial Mode 4 motors from Part 1
    mode4_motors = set()
    for name, d in cal_data.items():
        ids = RIGHT_THUMB_MOTORS if name == "Thumb" else dict(finger_specs)[name]
        vals_by_motor = {
            ids[0]: [d["mcp_neutral"][0], d["mcp_backward"][0]],
            ids[1]: [d["mcp_neutral"][1], d["mcp_backward"][1]],
            ids[2]: [d["pip"]["extend"], d["pip"]["flex"]],
            ids[3]: [d["dip"]["extend"], d["dip"]["flex"]],
        }
        if name == "Thumb":
            vals_by_motor[ids[0]].append(d["mcp_forward"][0])
            vals_by_motor[ids[1]].append(d["mcp_forward"][1])
        for m_id, v_list in vals_by_motor.items():
            if any(v < 0 or v > 4095 for v in v_list):
                mode4_motors.add(m_id)

    # Configure Operating Modes & Gentle Speed so non-active fingers can hold open
    for dxl_id in ALL_RIGHT_MOTORS:
        mode = EXT_POSITION_MODE if dxl_id in mode4_motors else POSITION_CONTROL_MODE
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, mode)
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, 20)
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, 60)

    # PART 2: Tip-to-Thumb Opposition Calibration
    print("\n=================================================================")
    print("   PART 2: RIGHT HAND TIP-TO-THUMB PINCH CALIBRATION             ")
    print("=================================================================")
    print("Non-active fingers will hold open; active finger + thumb stay limp.")

    recorded_pinches = {}
    for step, (name, f_ids) in enumerate(finger_specs, start=1):
        free_ids = set(f_ids + RIGHT_THUMB_MOTORS)
        for dxl_id in ALL_RIGHT_MOTORS:
            if dxl_id in free_ids:
                packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
            else:
                packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)
                packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_GOAL_POSITION, open_neutral[dxl_id] & 0xFFFFFFFF)

        input(f"\n  [{step}/4] Pose RIGHT {name.upper()} TIP touching THUMB TIP, then press ENTER...")
        snap = read_motors(f_ids + RIGHT_THUMB_MOTORS)
        recorded_pinches[name] = snap
        print(f"    Recorded {name} + Thumb: {snap}")

        for m_id, val in snap.items():
            if val < 0 or val > 4095:
                mode4_motors.add(m_id)

    # ==========================================================================
    # PRINT FINAL COPY-PASTE BLOCK
    # ==========================================================================
    print("\n=================================================================")
    print("       RIGHT HAND CALIBRATION COMPLETE - COPY BLOCK BELOW        ")
    print("=================================================================\n")

    for name, ids in finger_specs:
        d = cal_data[name]
        u = name.upper()
        print(f"# Right {name} Finger (IDs {ids[0]}-{ids[3]})")
        print(f"RIGHT_{u}_MCP_NEUTRAL  = {d['mcp_neutral']}")
        print(f"RIGHT_{u}_MCP_BACKWARD = {d['mcp_backward']}")
        print(f"RIGHT_{u}_PIP          = {d['pip']}")
        print(f"RIGHT_{u}_DIP          = {d['dip']}\n")

    print("# Right Thumb Finger (IDs 16-19)")
    print(f"RIGHT_THUMB_MCP_NEUTRAL  = {t['mcp_neutral']}")
    print(f"RIGHT_THUMB_MCP_FORWARD  = {t['mcp_forward']}")
    print(f"RIGHT_THUMB_MCP_BACKWARD = {t['mcp_backward']}")
    print(f"RIGHT_THUMB_PIP          = {t['pip']}")
    print(f"RIGHT_THUMB_DIP          = {t['dip']}\n")

    print("RIGHT_TIP_PINCHES = {")
    for name, snap in recorded_pinches.items():
        print(f"    '{name}': {snap},")
    print("}\n")

    print(f"[IMPORTANT] Right Hand motors requiring Mode 4 (<0 or >4095): {sorted(mode4_motors)}")
    print("=================================================================\n")

except KeyboardInterrupt:
    print("\n[WARNING] Calibration stopped by user.")

finally:
    for dxl_id in ALL_RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")