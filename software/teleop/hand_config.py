import math
import numpy as np

# ==============================================================================
# HARDWARE & BUS CONFIGURATION (DUAL-SMPS / DUAL-U2D2)
# ==============================================================================
RIGHT_PORT       = 'COM9'    # Right Hand: IDs 0-19  (SMPS #1)
LEFT_PORT        = 'COM10'   # Left Hand:  IDs 21-40 (SMPS #2)
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

RIGHT_MOTORS = list(range(0, 20))
LEFT_MOTORS  = list(range(21, 41))

RIGHT_MODE4_MOTORS = [0, 3, 7, 13, 15, 16]
LEFT_MODE4_MOTORS  = [25, 30, 34, 37, 39]

# Control Table Addresses (Protocol 2.0 - XL330)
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

# ==============================================================================
# VERIFIED CALIBRATION TABLES
# ==============================================================================
RIGHT_OPEN = {
    0: 19,    1: 2238,  2: 1510,  3: 3481,
    4: 1589,  5: 1378,  6: 2578,  7: 3505,
    8: 1500,  9: 1475,  10: 2549, 11: 503,
    12: 3910, 13: 856,  14: 529,  15: 3555,
    16: 288,  17: 2824, 18: 1457, 19: 2657,
}

RIGHT_CLOSE = {
    0: -997,  1: 1145,  2: 2336,  3: 4320,
    4: 458,   5: 395,   6: 3373,  7: 4231,
    8: 426,   9: 389,   10: 3391, 11: 1112,
    12: 2874, 13: -173, 14: 1566, 15: 4211,
    16: -562, 17: 1950, 18: 604,  19: 2084,
}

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

RIGHT_FINGER_IDS = {
    "Thumb":  [16, 17, 18, 19],
    "Index":  [0, 1, 2, 3],
    "Middle": [4, 5, 6, 7],
    "Ring":   [8, 9, 10, 11],
    "Pinky":  [12, 13, 14, 15],
}

LEFT_FINGER_IDS = {
    "Thumb":  [37, 38, 39, 40],
    "Index":  [21, 22, 23, 24],
    "Middle": [25, 26, 27, 28],
    "Ring":   [29, 30, 31, 32],
    "Pinky":  [33, 34, 35, 36],
}

# avp_stream 25/27-joint wrist-relative skeleton indices
ARKIT_CHAINS = {
    "Thumb":  (0, 1, 2, 3, 4),
    "Index":  (0, 6, 7, 8, 9),
    "Middle": (0, 11, 12, 13, 14),
    "Ring":   (0, 16, 17, 18, 19),
    "Pinky":  (0, 21, 22, 23, 24),
}

# ==============================================================================
# KINEMATIC RETARGETING & SAFETY CLAMPING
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

def ratios_to_motor_targets(ratios, open_map, close_map, finger_ids_map):
    targets = {}
    for fname, (r_mcp, r_pip, r_dip) in ratios.items():
        m_a, m_b, m_pip, m_dip = finger_ids_map[fname]
        targets[m_a]   = clamp_lerp(open_map[m_a],   close_map[m_a],   r_mcp)
        targets[m_b]   = clamp_lerp(open_map[m_b],   close_map[m_b],   r_mcp)
        targets[m_pip] = clamp_lerp(open_map[m_pip], close_map[m_pip], r_pip)
        targets[m_dip] = clamp_lerp(open_map[m_dip], close_map[m_dip], r_dip)
    return targets
