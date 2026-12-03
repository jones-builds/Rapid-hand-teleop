import sys
import time
import math
import numpy as np
from dynamixel_sdk import *
from avp_stream import VisionProStreamer

# ==============================================================================
# 1. ENTER YOUR VISION PRO LOCAL NETWORK IP HERE
# ==============================================================================
AVP_IP = "YOUR_AVP_IP"   # <-- Replace with the IP shown in Tracking Streamer

# ==============================================================================
# 2. LEFT HAND HARDWARE CONFIGURATION (COM10 | IDs 21-40)
# ==============================================================================
LEFT_PORT        = 'COM9'
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

LEFT_MOTORS       = list(range(21, 41))        # IDs 21 to 40
LEFT_MODE4_MOTORS = [25, 30, 34, 37, 39]       # Verified Mode 4 multi-turn IDs

# Control Table Addresses (Protocol 2.0)
ADDR_RETURN_DELAY_TIME = 9
ADDR_OPERATING_MODE    = 11
ADDR_TORQUE_ENABLE     = 64
ADDR_PROFILE_ACCEL     = 108
ADDR_PROFILE_VELOCITY  = 112
ADDR_GOAL_POSITION     = 116
ADDR_PRESENT_VOLTAGE   = 144

LEN_GOAL_POSITION      = 4
TORQUE_ENABLE          = 1
TORQUE_DISABLE         = 0
POSITION_CONTROL_MODE  = 3
EXT_POSITION_MODE      = 4

# Safe initial live-tracking speed cap (increase to 220/80 once tracking feels good)
TELEOP_VELOCITY = 140
TELEOP_ACCEL    = 45
LOOP_HZ         = 50.0
EMA_ALPHA       = 0.35

# ==============================================================================
# 3. VERIFIED LEFT HAND CALIBRATION (IDs 21-40)
# ==============================================================================
LEFT_OPEN = {
    21: 933,  22: 733,  23: 1963, 24: 541,   # Index
    25: 3503, 26: 2661, 27: 2555, 28: 3496,  # Middle
    29: 1085, 30: 4020, 31: 2542, 32: 1559,  # Ring
    33: 1740, 34: 3856, 35: 2005, 36: 1533,  # Pinky
    37: 3695, 38: 2553, 39: 3008, 40: 1503,  # Thumb
}

LEFT_CLOSE = {
    21: 1945, 22: 1759, 23: 3097, 24: 991,   # Index
    25: 4427, 26: 3623, 27: 3529, 28: 4075,  # Middle
    29: 2014, 30: 5058, 31: 3510, 32: 2150,  # Ring
    33: 2631, 34: 4794, 35: 3031, 36: 2069,  # Pinky
    37: 4424, 38: 3383, 39: 3714, 40: 314,   # Thumb
}

LEFT_FINGER_IDS = {
    "Thumb":  [37, 38, 39, 40],
    "Index":  [21, 22, 23, 24],
    "Middle": [25, 26, 27, 28],
    "Ring":   [29, 30, 31, 32],
    "Pinky":  [33, 34, 35, 36],
}

# avp_stream legacy/standard (25, 4, 4) wrist-relative joint indices:
# 0: wrist, 1-4: thumb, 5-9: index, 10-14: middle, 15-19: ring, 20-24: pinky
ARKIT_CHAINS = {
    "Thumb":  (0, 1, 2, 3, 4),
    "Index":  (0, 6, 7, 8, 9),
    "Middle": (0, 11, 12, 13, 14),
    "Ring":   (0, 16, 17, 18, 19),
    "Pinky":  (0, 21, 22, 23, 24),
}

# ==============================================================================
# 4. KINEMATIC RETARGETING & SAFETY CLAMPS
# ==============================================================================
def joint_angle_deg(p_prev, p_curr, p_next):
    v1 = p_curr - p_prev
    v2 = p_next - p_curr
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-6 or n2 < 1e-6:
        return 0.0
    cos_theta = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
    return math.degrees(math.acos(cos_theta))

def extract_finger_ratios(joints_nx4x4):
    pts = joints_nx4x4[:, :3, 3]
    ratios = {}
    for fname, (w_idx, mcp_idx, pip_idx, dip_idx, tip_idx) in ARKIT_CHAINS.items():
        ang_mcp = joint_angle_deg(pts[w_idx],   pts[mcp_idx], pts[pip_idx])
        ang_pip = joint_angle_deg(pts[mcp_idx], pts[pip_idx], pts[dip_idx])
        ang_dip = joint_angle_deg(pts[pip_idx], pts[dip_idx], pts[tip_idx])

        if fname == "Thumb":
            r_mcp = np.clip((ang_mcp - 15.0) / 45.0, 0.0, 1.0)
            r_pip = np.clip((ang_pip - 10.0) / 55.0, 0.0, 1.0)
            r_dip = np.clip((ang_dip - 10.0) / 65.0, 0.0, 1.0)
        else:
            r_mcp = np.clip((ang_mcp - 10.0) / 75.0, 0.0, 1.0)
            r_pip = np.clip((ang_pip - 10.0) / 85.0, 0.0, 1.0)
            r_dip = np.clip((ang_dip - 5.0)  / 70.0, 0.0, 1.0)

        ratios[fname] = (float(r_mcp), float(r_pip), float(r_dip))
    return ratios

def clamp_lerp(open_tick, close_tick, ratio):
    raw = int(round(open_tick + ratio * (close_tick - open_tick)))
    lo, hi = min(open_tick, close_tick), max(open_tick, close_tick)
    return max(lo, min(hi, raw))

def ratios_to_left_targets(ratios):
    targets = {}
    for fname, (r_mcp, r_pip, r_dip) in ratios.items():
        m_a, m_b, m_pip, m_dip = LEFT_FINGER_IDS[fname]
        targets[m_a]   = clamp_lerp(LEFT_OPEN[m_a],   LEFT_CLOSE[m_a],   r_mcp)
        targets[m_b]   = clamp_lerp(LEFT_OPEN[m_b],   LEFT_CLOSE[m_b],   r_mcp)
        targets[m_pip] = clamp_lerp(LEFT_OPEN[m_pip], LEFT_CLOSE[m_pip], r_pip)
        targets[m_dip] = clamp_lerp(LEFT_OPEN[m_dip], LEFT_CLOSE[m_dip], r_dip)
    return targets

# ==============================================================================
# 5. DYNAMIXEL INITIALIZATION (COM10 ONLY)
# ==============================================================================
packetHandler   = PacketHandler(PROTOCOL_VERSION)
leftPortHandler = PortHandler(LEFT_PORT)
leftSyncWrite   = GroupSyncWrite(leftPortHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not leftPortHandler.openPort() or not leftPortHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open Left Hand on {LEFT_PORT}. Check USB cable.")
    sys.exit(1)

def init_left_bus():
    voltages = []
    missing  = []
    for dxl_id in LEFT_MOTORS:
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_RETURN_DELAY_TIME, 0)
        mode = EXT_POSITION_MODE if dxl_id in LEFT_MODE4_MOTORS else POSITION_CONTROL_MODE
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_OPERATING_MODE, mode)
        packetHandler.write4ByteTxRx(leftPortHandler, dxl_id, ADDR_PROFILE_ACCEL, TELEOP_ACCEL)
        packetHandler.write4ByteTxRx(leftPortHandler, dxl_id, ADDR_PROFILE_VELOCITY, TELEOP_VELOCITY)
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

        v_raw, res, _ = packetHandler.read1ByteTxRx(leftPortHandler, dxl_id, ADDR_PRESENT_VOLTAGE)
        if res == COMM_SUCCESS:
            voltages.append(v_raw / 10.0)
        else:
            missing.append(dxl_id)

    min_v = min(voltages) if voltages else 0.0
    print(f"  Left Hand ({LEFT_PORT}): {len(voltages)}/20 online | Voltage = {min_v:.1f}V | Missing = {missing if missing else 'None'}")

def send_left_hand(targets):
    leftSyncWrite.clearParam()
    for dxl_id, pos in targets.items():
        val = int(pos) & 0xFFFFFFFF
        leftSyncWrite.addParam(dxl_id, [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ])
    leftSyncWrite.txPacket()

# ==============================================================================
# 6. MAIN LIVE TELEOP LOOP
# ==============================================================================
try:
    print("\n==================================================================")
    print("      LEFT HAND LIVE VISION PRO TELEOP (COM10 | IDs 21-40)        ")
    print("==================================================================")

    init_left_bus()
    send_left_hand(LEFT_OPEN)
    time.sleep(1.0)

    print(f"\nConnecting to Vision Pro at {AVP_IP}...")
    streamer = VisionProStreamer(ip=AVP_IP)
    print("[CONNECTED] Hold your LEFT hand in front of Vision Pro! (Ctrl+C to stop)")

    filtered_left = {m: float(LEFT_OPEN[m]) for m in LEFT_MOTORS}
    dt_target = 1.0 / LOOP_HZ
    frame_count = 0

    while True:
        loop_start = time.time()
        latest = streamer.get_latest()

        # Extract (25, 4, 4) left_fingers array cleanly
        l_joints = np.asarray(latest["left_fingers"])

        # Guard against uninitialized zero frames before Vision Pro sees your left hand
        if l_joints is not None and l_joints.ndim == 3 and l_joints.shape[0] >= 25 and np.linalg.norm(l_joints[9, :3, 3]) > 1e-4:
            ratios = extract_finger_ratios(l_joints)
            raw_l  = ratios_to_left_targets(ratios)

            for m_id in LEFT_MOTORS:
                filtered_left[m_id] = (1.0 - EMA_ALPHA) * filtered_left[m_id] + EMA_ALPHA * raw_l[m_id]

            send_left_hand({m: int(round(filtered_left[m])) for m in LEFT_MOTORS})

            frame_count += 1
            if frame_count % 50 == 0:
                idx_curl = ratios["Index"][1]
                print(f"  [LIVE] Frame {frame_count:5d} | Index Curl = {idx_curl:.2f} | PIP(23) = {int(filtered_left[23])}")

        sleep_time = dt_target - (time.time() - loop_start)
        if sleep_time > 0:
            time.sleep(sleep_time)

except KeyboardInterrupt:
    print("\n[STOP] Left-hand teleop stopped by user.")

finally:
    print("Homing Left Hand open & disabling torque...")
    send_left_hand(LEFT_OPEN)
    time.sleep(0.6)
    for dxl_id in LEFT_MOTORS:
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    leftPortHandler.closePort()
    print("Port COM10 closed safely.")