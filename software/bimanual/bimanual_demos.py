import sys
import time
import math
from dynamixel_sdk import *

# ==============================================================================
# DUAL-SMPS / DUAL-U2D2 CONFIGURATION (40x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
RIGHT_PORT       = 'COM10'   # Right Hand: IDs 0-19  (Dedicated SMPS #1)
LEFT_PORT        = 'COM9'  # Left Hand:  IDs 21-40 (Dedicated SMPS #2)
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

RIGHT_MOTORS = list(range(0, 20))    # 0 to 19
LEFT_MOTORS  = list(range(21, 41))   # 21 to 40

# Verified Mode 4 (Extended Position Control Mode) Motor IDs
RIGHT_MODE4_MOTORS = [0, 3, 7, 13, 15, 16]
LEFT_MODE4_MOTORS  = [25, 30, 34, 37, 39]

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE    = 11
ADDR_TORQUE_ENABLE     = 64
ADDR_HARDWARE_ERROR    = 70
ADDR_PROFILE_ACCEL     = 108
ADDR_PROFILE_VELOCITY  = 112
ADDR_GOAL_POSITION     = 116
ADDR_PRESENT_VOLTAGE   = 144

LEN_GOAL_POSITION      = 4
TORQUE_ENABLE          = 1
TORQUE_DISABLE         = 0
POSITION_CONTROL_MODE  = 3
EXT_POSITION_MODE      = 4

DEFAULT_VELOCITY = 85
DEFAULT_ACCEL    = 28

# ==============================================================================
# VERIFIED RIGHT HAND CALIBRATION (IDs 0-19)
# ==============================================================================
RIGHT_OPEN = {
    0: 19,    1: 2238,  2: 1510,  3: 3481,   # Index
    4: 1589,  5: 1378,  6: 2578,  7: 3505,   # Middle
    8: 1500,  9: 1475,  10: 2549, 11: 503,   # Ring
    12: 3910, 13: 856,  14: 529,  15: 3555,  # Pinky
    16: 288,  17: 2824, 18: 1457, 19: 2657,  # Thumb
}

RIGHT_CLOSE = {
    0: -997,  1: 1145,  2: 2336,  3: 4320,   # Index
    4: 458,   5: 395,   6: 3373,  7: 4231,   # Middle
    8: 426,   9: 389,   10: 3391, 11: 1112,  # Ring
    12: 2874, 13: -173, 14: 1566, 15: 4211,  # Pinky
    16: -562, 17: 1950, 18: 604,  19: 2084,  # Thumb
}

RIGHT_THUMB_FLARE = {16: 129, 17: 2903, 18: 1481, 19: 2670}

RIGHT_TIP_PINCHES = {
    'Index':  {0: -716, 1: 1327, 2: 2375, 3: 4092, 16: 504,  17: 1496, 18: 1478, 19: 1420},
    'Middle': {4: 642,  5: 421,  6: 3053, 7: 3903, 16: 228,  17: 1369, 18: 1381, 19: 1420},
    'Ring':   {8: 615,  9: 594,  10: 3217, 11: 1053, 16: -172, 17: 1514, 18: 1397, 19: 1419},
    'Pinky':  {12: 2840, 13: -202, 14: 1214, 15: 3851, 16: -532, 17: 1845, 18: 907, 19: 2046},
}

RIGHT_FINGER_IDS = {
    "Index": [0, 1, 2, 3], "Middle": [4, 5, 6, 7],
    "Ring": [8, 9, 10, 11], "Pinky": [12, 13, 14, 15], "Thumb": [16, 17, 18, 19]
}

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION (IDs 21-40)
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

LEFT_THUMB_FLARE = {37: 3996, 38: 2669, 39: 3008, 40: 1503}

LEFT_TIP_PINCHES = {
    'Index':  {21: 1964, 22: 1724, 23: 2862, 24: 634,  37: 3702, 38: 2692, 39: 3741, 40: 346},
    'Middle': {25: 4540, 26: 3583, 27: 3390, 28: 4055, 37: 3782, 38: 2705, 39: 4254, 40: 783},
    'Ring':   {29: 2066, 30: 5030, 31: 3247, 32: 1779, 37: 4089, 38: 3169, 39: 4275, 40: 1294},
    'Pinky':  {33: 2626, 34: 4518, 35: 2993, 36: 1546, 37: 4589, 38: 3560, 39: 4122, 40: 1621},
}

LEFT_FINGER_IDS = {
    "Index": [21, 22, 23, 24], "Middle": [25, 26, 27, 28],
    "Ring": [29, 30, 31, 32], "Pinky": [33, 34, 35, 36], "Thumb": [37, 38, 39, 40]
}

# ==============================================================================
# INITIALIZE COM9 (RIGHT) & COM10 (LEFT)
# ==============================================================================
packetHandler    = PacketHandler(PROTOCOL_VERSION)
rightPortHandler = PortHandler(RIGHT_PORT)
leftPortHandler  = PortHandler(LEFT_PORT)

rightSyncWrite = GroupSyncWrite(rightPortHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)
leftSyncWrite  = GroupSyncWrite(leftPortHandler,  packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not rightPortHandler.openPort() or not rightPortHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open Right Hand on {RIGHT_PORT}. Check USB cable.")
    sys.exit(1)

if not leftPortHandler.openPort() or not leftPortHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open Left Hand on {LEFT_PORT}. Check USB cable.")
    rightPortHandler.closePort()
    sys.exit(1)

def init_hand_bus(port_h, motor_ids, mode4_ids, label):
    voltages = []
    missing  = []
    for dxl_id in motor_ids:
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
        mode = EXT_POSITION_MODE if dxl_id in mode4_ids else POSITION_CONTROL_MODE
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_OPERATING_MODE, mode)
        packetHandler.write4ByteTxRx(port_h, dxl_id, ADDR_PROFILE_ACCEL, DEFAULT_ACCEL)
        packetHandler.write4ByteTxRx(port_h, dxl_id, ADDR_PROFILE_VELOCITY, DEFAULT_VELOCITY)
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

        v_raw, res, _ = packetHandler.read1ByteTxRx(port_h, dxl_id, ADDR_PRESENT_VOLTAGE)
        if res == COMM_SUCCESS:
            voltages.append(v_raw / 10.0)
        else:
            missing.append(dxl_id)

    min_v = min(voltages) if voltages else 0.0
    print(f"  {label}: {len(voltages)}/20 online | SMPS Voltage = {min_v:.1f}V | Missing = {missing if missing else 'None'}")

def set_both_dynamics(velocity, accel):
    """Updates Profile Velocity & Acceleration via fast GroupSyncWrite on both buses."""
    for port_h, ids in [(rightPortHandler, RIGHT_MOTORS), (leftPortHandler, LEFT_MOTORS)]:
        sw_acc = GroupSyncWrite(port_h, packetHandler, ADDR_PROFILE_ACCEL, 4)
        sw_vel = GroupSyncWrite(port_h, packetHandler, ADDR_PROFILE_VELOCITY, 4)
        p_acc  = [DXL_LOBYTE(DXL_LOWORD(accel)), DXL_HIBYTE(DXL_LOWORD(accel)), DXL_LOBYTE(DXL_HIWORD(accel)), DXL_HIBYTE(DXL_HIWORD(accel))]
        p_vel  = [DXL_LOBYTE(DXL_LOWORD(velocity)), DXL_HIBYTE(DXL_LOWORD(velocity)), DXL_LOBYTE(DXL_HIWORD(velocity)), DXL_HIBYTE(DXL_HIWORD(velocity))]
        for dxl_id in ids:
            sw_acc.addParam(dxl_id, p_acc)
            sw_vel.addParam(dxl_id, p_vel)
        sw_acc.txPacket()
        sw_vel.txPacket()

# ==============================================================================
# SYNCHRONIZED 40-MOTOR DISPATCH HELPERS
# ==============================================================================
def _pack_sync(sync_writer, targets):
    sync_writer.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos) & 0xFFFFFFFF
        sync_writer.addParam(dxl_id, [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ])

def sync_both_hands(right_targets=None, left_targets=None):
    """Packs both serial buffers first, then transmits both packets back-to-back."""
    if right_targets:
        _pack_sync(rightSyncWrite, right_targets)
    if left_targets:
        _pack_sync(leftSyncWrite, left_targets)
    if right_targets:
        rightSyncWrite.txPacket()
    if left_targets:
        leftSyncWrite.txPacket()

def lerp(a, b, t):
    return int(round(a + t * (b - a)))

def build_hand_ratios(open_map, close_map, finger_ids_map, ratios):
    targets = {}
    for fname, ratio in ratios.items():
        for m_id in finger_ids_map[fname]:
            targets[m_id] = lerp(open_map[m_id], close_map[m_id], ratio)
    return targets

def home_both_open():
    sync_both_hands(RIGHT_OPEN, LEFT_OPEN)

# ==============================================================================
# BIMANUAL PERFORMANCES
# ==============================================================================
def action_mirrored_grasp(hold_sec=2.5):
    print("\n[ACTION 1] Bimanual Mirrored Full Power Grasp & Hold...")
    r_mcp = [0, 1, 4, 5, 8, 9, 12, 13, 16, 17]
    l_mcp = [21, 22, 25, 26, 29, 30, 33, 34, 37, 38]
    r_pip_dip = [2, 3, 6, 7, 10, 11, 14, 15, 18, 19]
    l_pip_dip = [23, 24, 27, 28, 31, 32, 35, 36, 39, 40]

    # Stage 1: Flex MCP bases & oppose both Thumbs
    sync_both_hands({m: RIGHT_CLOSE[m] for m in r_mcp}, {m: LEFT_CLOSE[m] for m in l_mcp})
    time.sleep(0.85)

    # Stage 2: Full 100% PIP & DIP closure across all 40 motors
    sync_both_hands({m: RIGHT_CLOSE[m] for m in r_pip_dip}, {m: LEFT_CLOSE[m] for m in l_pip_dip})
    time.sleep(hold_sec)

    # Distal-first release
    sync_both_hands({m: RIGHT_OPEN[m] for m in r_pip_dip}, {m: LEFT_OPEN[m] for m in l_pip_dip})
    time.sleep(0.75)
    home_both_open()
    time.sleep(1.1)

def action_count_one_to_ten():
    print("\n[ACTION 2] Bimanual Counting 1 -> 10 (Right 1-5, Left 6-10)...")
    sync_both_hands(RIGHT_CLOSE, LEFT_CLOSE)
    time.sleep(1.2)

    order = ["Index", "Middle", "Ring", "Pinky", "Thumb"]
    r_pose = RIGHT_CLOSE.copy()
    l_pose = LEFT_CLOSE.copy()

    for idx, fname in enumerate(order, start=1):
        print(f"  -> Count {idx:2d} (Right {fname})")
        for m_id in RIGHT_FINGER_IDS[fname]:
            r_pose[m_id] = RIGHT_OPEN[m_id]
        sync_both_hands(right_targets=r_pose)
        time.sleep(0.50)

    for idx, fname in enumerate(order, start=6):
        print(f"  -> Count {idx:2d} (Left {fname})")
        for m_id in LEFT_FINGER_IDS[fname]:
            l_pose[m_id] = LEFT_OPEN[m_id]
        sync_both_hands(left_targets=l_pose)
        time.sleep(0.50)

    time.sleep(0.9)

def action_eight_finger_wave(duration_sec=6.0):
    print(f"\n[ACTION 3] High-Speed 8-Finger Mexican Wave ({duration_sec:.1f}s)...")
    set_both_dynamics(velocity=140, accel=50)

    right_order = ["Pinky", "Ring", "Middle", "Index"]
    left_order  = ["Index", "Middle", "Ring", "Pinky"]
    phase_step  = math.pi / 4.0
    freq_hz     = 0.65

    t_start = time.time()
    while (time.time() - t_start) < duration_sec:
        elapsed = time.time() - t_start
        r_ratios = {"Thumb": 0.15}
        l_ratios = {"Thumb": 0.15}

        for i, fname in enumerate(right_order):
            wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * freq_hz * elapsed - i * phase_step))
            r_ratios[fname] = 0.05 + 0.80 * wave

        for j, fname in enumerate(left_order, start=4):
            wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * freq_hz * elapsed - j * phase_step))
            l_ratios[fname] = 0.05 + 0.80 * wave

        sync_both_hands(
            build_hand_ratios(RIGHT_OPEN, RIGHT_CLOSE, RIGHT_FINGER_IDS, r_ratios),
            build_hand_ratios(LEFT_OPEN,  LEFT_CLOSE,  LEFT_FINGER_IDS,  l_ratios)
        )
        time.sleep(0.025)

    set_both_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    home_both_open()
    time.sleep(1.1)

def action_dual_tip_pinches():
    print("\n[ACTION 4] Synchronized Dual Tip-to-Thumb Pinch Ladder...")
    for fname in ["Index", "Middle", "Ring", "Pinky", "Ring", "Middle", "Index"]:
        print(f"  -> Both Hands Pinching: Thumb + {fname}")
        r_pinch = RIGHT_TIP_PINCHES[fname]
        l_pinch = LEFT_TIP_PINCHES[fname]

        r_hover = {m: lerp(RIGHT_OPEN[m], r_pinch[m], 0.35) if m in r_pinch else RIGHT_OPEN[m] for m in RIGHT_MOTORS}
        l_hover = {m: lerp(LEFT_OPEN[m],  l_pinch[m], 0.35) if m in l_pinch else LEFT_OPEN[m]  for m in LEFT_MOTORS}
        sync_both_hands(r_hover, l_hover)
        time.sleep(0.45)

        r_full = RIGHT_OPEN.copy()
        r_full.update(r_pinch)
        l_full = LEFT_OPEN.copy()
        l_full.update(l_pinch)
        sync_both_hands(r_full, l_full)
        time.sleep(1.0)

    home_both_open()
    time.sleep(1.1)

def action_bimanual_handover():
    print("\n[ACTION 5] Bimanual Object Handover (Right -> Dual Grip -> Left)...")
    sync_both_hands(RIGHT_CLOSE, LEFT_OPEN)
    time.sleep(1.4)

    print("  -> Dual-grip transfer...")
    sync_both_hands(RIGHT_CLOSE, LEFT_CLOSE)
    time.sleep(1.1)

    print("  -> Left Hand holds while Right releases...")
    sync_both_hands(RIGHT_OPEN, LEFT_CLOSE)
    time.sleep(1.5)

    home_both_open()
    time.sleep(1.1)

def action_starburst_finale():
    print("\n[ACTION 6] Finale: Dual Thumbs-Up -> Peace -> 40-Motor Starburst!")
    # 1. Dual Thumbs-Up
    r_tu = RIGHT_CLOSE.copy()
    r_tu.update(RIGHT_THUMB_FLARE)
    l_tu = LEFT_CLOSE.copy()
    l_tu.update(LEFT_THUMB_FLARE)
    sync_both_hands(r_tu, l_tu)
    time.sleep(1.6)

    # 2. Dual Peace Signs
    r_peace = build_hand_ratios(RIGHT_OPEN, RIGHT_CLOSE, RIGHT_FINGER_IDS, {"Index": 0.0, "Middle": 0.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    l_peace = build_hand_ratios(LEFT_OPEN,  LEFT_CLOSE,  LEFT_FINGER_IDS,  {"Index": 0.0, "Middle": 0.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    sync_both_hands(r_peace, l_peace)
    time.sleep(1.6)

    # 3. Tight Fist -> High-Speed Starburst Snap
    set_both_dynamics(velocity=55, accel=18)
    sync_both_hands(RIGHT_CLOSE, LEFT_CLOSE)
    time.sleep(1.4)

    set_both_dynamics(velocity=160, accel=60)
    r_star = RIGHT_OPEN.copy()
    r_star.update(RIGHT_THUMB_FLARE)
    l_star = LEFT_OPEN.copy()
    l_star.update(LEFT_THUMB_FLARE)
    sync_both_hands(r_star, l_star)
    time.sleep(1.6)

    set_both_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    home_both_open()
    time.sleep(1.0)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("  BIMANUAL HANDS (DUAL SMPS | COM9 RIGHT: 0-19 | COM10 LEFT: 21-40) ")
    print("==================================================================")

    print("\n[INIT] Initializing both buses & verifying dedicated SMPS rails...")
    init_hand_bus(rightPortHandler, RIGHT_MOTORS, RIGHT_MODE4_MOTORS, "Right Hand (COM9 / SMPS #1)")
    init_hand_bus(leftPortHandler,  LEFT_MOTORS,  LEFT_MODE4_MOTORS,  "Left Hand  (COM10 / SMPS #2)")
    time.sleep(0.5)

    print("\n[HOME] Moving all 40 motors to Open Neutral...")
    home_both_open()
    time.sleep(1.8)

    action_mirrored_grasp(hold_sec=2.5)
    action_count_one_to_ten()
    action_eight_finger_wave(duration_sec=6.0)
    action_dual_tip_pinches()
    action_bimanual_handover()
    action_starburst_finale()

    print("\n--- All 40-Motor Dual-SMPS Bimanual Performances Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across all 40 motors and closing ports...")
    for dxl_id in RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(rightPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    for dxl_id in LEFT_MOTORS:
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    rightPortHandler.closePort()
    leftPortHandler.closePort()
    print(f"Ports {RIGHT_PORT} and {LEFT_PORT} closed safely.")