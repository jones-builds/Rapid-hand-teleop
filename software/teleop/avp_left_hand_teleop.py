import sys
import time
import numpy as np
from dynamixel_sdk import *
from avp_stream import VisionProStreamer
from hand_config import (
    LEFT_PORT, BAUDRATE, PROTOCOL_VERSION,
    LEFT_MOTORS, LEFT_MODE4_MOTORS,
    ADDR_RETURN_DELAY_TIME, ADDR_OPERATING_MODE, ADDR_TORQUE_ENABLE,
    ADDR_PROFILE_ACCEL, ADDR_PROFILE_VELOCITY, ADDR_GOAL_POSITION,
    ADDR_PRESENT_VOLTAGE, LEN_GOAL_POSITION,
    TORQUE_ENABLE, TORQUE_DISABLE, POSITION_CONTROL_MODE, EXT_POSITION_MODE,
    LEFT_OPEN, LEFT_CLOSE, LEFT_FINGER_IDS,
    extract_finger_ratios, ratios_to_motor_targets
)

# ==============================================================================
# CONFIGURATION
# ==============================================================================
AVP_TARGET      = "YOUR_AVP_IP"  # Vision Pro Local IP or 7-char Room Code
TELEOP_VELOCITY = 140              # Increase to 220 once tracking feels smooth
TELEOP_ACCEL    = 45               # Increase to 80 once tracking feels smooth
LOOP_HZ         = 50.0
EMA_ALPHA       = 0.35

# ==============================================================================
# DYNAMIXEL INITIALIZATION (COM10 ONLY)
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
# MAIN LIVE TELEOP LOOP
# ==============================================================================
try:
    print("\n==================================================================")
    print("      LEFT HAND LIVE VISION PRO TELEOP (COM10 | IDs 21-40)        ")
    print("==================================================================")

    init_left_bus()
    send_left_hand(LEFT_OPEN)
    time.sleep(1.0)

    print(f"\nConnecting to Vision Pro at {AVP_TARGET}...")
    streamer = VisionProStreamer(ip=AVP_TARGET)
    print("[CONNECTED] Hold your LEFT hand in front of Vision Pro! (Ctrl+C to stop)")

    filtered_left = {m: float(LEFT_OPEN[m]) for m in LEFT_MOTORS}
    dt_target = 1.0 / LOOP_HZ
    frame_count = 0

    while True:
        loop_start = time.time()
        latest = streamer.get_latest()
        l_joints = np.asarray(latest["left_fingers"])

        if l_joints is not None and l_joints.ndim == 3 and l_joints.shape[0] >= 25 and np.linalg.norm(l_joints[9, :3, 3]) > 1e-4:
            ratios = extract_finger_ratios(l_joints)
            raw_l  = ratios_to_motor_targets(ratios, LEFT_OPEN, LEFT_CLOSE, LEFT_FINGER_IDS)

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
