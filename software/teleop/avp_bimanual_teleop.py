import sys
import time
import math
import numpy as np
from dynamixel_sdk import *
from hand_config import (
    RIGHT_PORT, LEFT_PORT, BAUDRATE, PROTOCOL_VERSION,
    RIGHT_MOTORS, LEFT_MOTORS, RIGHT_MODE4_MOTORS, LEFT_MODE4_MOTORS,
    ADDR_RETURN_DELAY_TIME, ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE,
    ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY, ADDR_GOAL_POSITION,
    LEN_GOAL_POSITION, TORQUE_ENABLE, TORQUE_DISABLE,
    POSITION_CONTROL_MODE, EXT_POSITION_MODE,
    RIGHT_OPEN, RIGHT_CLOSE, LEFT_OPEN, LEFT_CLOSE,
    RIGHT_FINGER_IDS, LEFT_FINGER_IDS, ARKIT_CHAINS,
    extract_finger_ratios, ratios_to_motor_targets
)

# ==============================================================================
# TELEOP MODE SWITCH (SET TO False WHEN CONNECTING REAL APPLE VISION PRO)
# ==============================================================================
USE_MOCK_SIMULATOR = False            # True = offline wave test | False = live Vision Pro
AVP_TARGET         = "YOUR_AVP_IP"  # Vision Pro Local IP or 7-char Room Code

TELEOP_VELOCITY    = 220
TELEOP_ACCEL       = 80
LOOP_HZ            = 50.0
EMA_ALPHA          = 0.35

# ==============================================================================
# OFFLINE MOCK HAND GENERATOR (FOR TESTING WITHOUT VISION PRO)
# ==============================================================================
def generate_mock_hand_25x4x4(t_sec, phase_offset=0.0):
    mats = np.repeat(np.eye(4)[None, :, :], 25, axis=0)
    for f_i, (_, (w_idx, mcp_idx, pip_idx, dip_idx, tip_idx)) in enumerate(ARKIT_CHAINS.items()):
        curl = 0.5 * (1.0 - math.cos(1.6 * t_sec + phase_offset - f_i * 0.35))
        a1 = math.radians(10.0 + 75.0 * curl)
        a2 = a1 + math.radians(10.0 + 85.0 * curl)
        a3 = a2 + math.radians(5.0  + 70.0 * curl)

        p_w   = np.array([0.0, f_i * 0.02, 0.0])
        p_mcp = p_w   + np.array([0.08, 0.0, 0.0])
        p_pip = p_mcp + 0.04 * np.array([math.cos(a1), 0.0, -math.sin(a1)])
        p_dip = p_pip + 0.03 * np.array([math.cos(a2), 0.0, -math.sin(a2)])
        p_tip = p_dip + 0.02 * np.array([math.cos(a3), 0.0, -math.sin(a3)])

        for idx, pt in zip([w_idx, mcp_idx, pip_idx, dip_idx, tip_idx], [p_w, p_mcp, p_pip, p_dip, p_tip]):
            mats[idx, :3, 3] = pt
    return mats

# ==============================================================================
# DYNAMIXEL DUAL-BUS INITIALIZATION & SYNC WRITE (COM9 + COM10)
# ==============================================================================
packetHandler    = PacketHandler(PROTOCOL_VERSION)
rightPortHandler = PortHandler(RIGHT_PORT)
leftPortHandler  = PortHandler(LEFT_PORT)

rightSyncWrite = GroupSyncWrite(rightPortHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)
leftSyncWrite  = GroupSyncWrite(leftPortHandler,  packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not rightPortHandler.openPort() or not rightPortHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Could not open Right Hand on {RIGHT_PORT}")
    sys.exit(1)

if not leftPortHandler.openPort() or not leftPortHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Could not open Left Hand on {LEFT_PORT}")
    rightPortHandler.closePort()
    sys.exit(1)

def init_teleop_bus(port_h, motor_ids, mode4_ids):
    for dxl_id in motor_ids:
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_RETURN_DELAY_TIME, 0)
        mode = EXT_POSITION_MODE if dxl_id in mode4_ids else POSITION_CONTROL_MODE
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_OPERATING_MODE, mode)
        packetHandler.write4ByteTxRx(port_h, dxl_id, ADDR_PROFILE_ACCEL, TELEOP_ACCEL)
        packetHandler.write4ByteTxRx(port_h, dxl_id, ADDR_PROFILE_VELOCITY, TELEOP_VELOCITY)
        packetHandler.write1ByteTxRx(port_h, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

def sync_both_hands(right_targets, left_targets):
    rightSyncWrite.clearParam()
    for dxl_id, pos in right_targets.items():
        val = int(pos) & 0xFFFFFFFF
        rightSyncWrite.addParam(dxl_id, [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ])

    leftSyncWrite.clearParam()
    for dxl_id, pos in left_targets.items():
        val = int(pos) & 0xFFFFFFFF
        leftSyncWrite.addParam(dxl_id, [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ])

    rightSyncWrite.txPacket()
    leftSyncWrite.txPacket()

# ==============================================================================
# MAIN 50 Hz BIMANUAL TELEOP LOOP
# ==============================================================================
try:
    print("\n==================================================================")
    print("   BIMANUAL AVP TELEOP BRIDGE (COM9 RIGHT: 0-19 | COM10 LEFT: 21-40)")
    print("==================================================================")

    init_teleop_bus(rightPortHandler, RIGHT_MOTORS, RIGHT_MODE4_MOTORS)
    init_teleop_bus(leftPortHandler,  LEFT_MOTORS,  LEFT_MODE4_MOTORS)
    sync_both_hands(RIGHT_OPEN, LEFT_OPEN)
    time.sleep(1.0)

    if USE_MOCK_SIMULATOR:
        print("\n[MODE] OFFLINE MOCK SIMULATOR ACTIVE (Ctrl+C to stop)...")
        streamer = None
    else:
        from avp_stream import VisionProStreamer
        print(f"\n[MODE] CONNECTING TO VISION PRO ({AVP_TARGET})...")
        streamer = VisionProStreamer(ip=AVP_TARGET)
        print("[CONNECTED] Streaming live bimanual hand tracking! (Ctrl+C to stop)")

    filtered_right = {m: float(RIGHT_OPEN[m]) for m in RIGHT_MOTORS}
    filtered_left  = {m: float(LEFT_OPEN[m])  for m in LEFT_MOTORS}

    dt_target = 1.0 / LOOP_HZ
    t0 = time.time()
    frame_count = 0

    while True:
        loop_start = time.time()
        elapsed = loop_start - t0

        if USE_MOCK_SIMULATOR:
            r_joints = generate_mock_hand_25x4x4(elapsed, phase_offset=0.0)
            l_joints = generate_mock_hand_25x4x4(elapsed, phase_offset=math.pi / 2.0)
            r_valid, l_valid = True, True
        else:
            latest = streamer.get_latest()
            r_joints = np.asarray(latest["right_fingers"])
            l_joints = np.asarray(latest["left_fingers"])
            r_valid = r_joints is not None and r_joints.ndim == 3 and r_joints.shape[0] >= 25 and np.linalg.norm(r_joints[9, :3, 3]) > 1e-4
            l_valid = l_joints is not None and l_joints.ndim == 3 and l_joints.shape[0] >= 25 and np.linalg.norm(l_joints[9, :3, 3]) > 1e-4

        if r_valid:
            raw_r = ratios_to_motor_targets(extract_finger_ratios(r_joints), RIGHT_OPEN, RIGHT_CLOSE, RIGHT_FINGER_IDS)
            for m_id in RIGHT_MOTORS:
                filtered_right[m_id] = (1.0 - EMA_ALPHA) * filtered_right[m_id] + EMA_ALPHA * raw_r[m_id]

        if l_valid:
            raw_l = ratios_to_motor_targets(extract_finger_ratios(l_joints), LEFT_OPEN, LEFT_CLOSE, LEFT_FINGER_IDS)
            for m_id in LEFT_MOTORS:
                filtered_left[m_id] = (1.0 - EMA_ALPHA) * filtered_left[m_id] + EMA_ALPHA * raw_l[m_id]

        sync_both_hands(
            {m: int(round(filtered_right[m])) for m in RIGHT_MOTORS},
            {m: int(round(filtered_left[m]))  for m in LEFT_MOTORS}
        )

        frame_count += 1
        if frame_count % 50 == 0:
            print(f"  [LIVE 50Hz] Frame {frame_count:5d} | R_PIP(2)={int(filtered_right[2])} | L_PIP(23)={int(filtered_left[23])}")

        sleep_time = dt_target - (time.time() - loop_start)
        if sleep_time > 0:
            time.sleep(sleep_time)

except KeyboardInterrupt:
    print("\n[STOP] Bimanual teleop stopped by user.")

finally:
    print("Homing open & disabling torque across all 40 motors...")
    sync_both_hands(RIGHT_OPEN, LEFT_OPEN)
    time.sleep(0.6)
    for dxl_id in RIGHT_MOTORS:
        packetHandler.write1ByteTxRx(rightPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    for dxl_id in LEFT_MOTORS:
        packetHandler.write1ByteTxRx(leftPortHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    rightPortHandler.closePort()
    leftPortHandler.closePort()
    print("Ports COM9 and COM10 closed safely.")
