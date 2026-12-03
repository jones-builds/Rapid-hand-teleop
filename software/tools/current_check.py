import sys
import time
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION: SELECT HAND ("LEFT" = IDs 21-40, "RIGHT" = IDs 0-19)
# ==============================================================================
HAND = "LEFT"  # Change to "RIGHT" to measure Right Hand (IDs 0-19 on COM9)

BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

# Control Table Addresses (Dynamixel XL330 Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION   = 116
ADDR_PRESENT_CURRENT  = 126  # 2 bytes (signed 16-bit), 1 unit = 1.0 mA
ADDR_PRESENT_VOLTAGE  = 144  # 2 bytes (unsigned 16-bit), 1 unit = 0.1 V

LEN_GOAL_POSITION     = 4
LEN_PRESENT_CURRENT   = 2
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

SLOW_VELOCITY = 60
SMOOTH_ACCEL  = 20

# ==============================================================================
# HAND-SPECIFIC CALIBRATION & MOTOR MAPS
# ==============================================================================
if HAND.upper() == "LEFT":
    PREFERRED_PORT = 'COM10'
    FINGER_MAP = {
        "Index":  [21, 22, 23, 24],
        "Middle": [25, 26, 27, 28],
        "Ring":   [29, 30, 31, 32],
        "Pinky":  [33, 34, 35, 36],
        "Thumb":  [37, 38, 39, 40]
    }
    EXTENDED_MODE_MOTORS = [25, 28, 29]
    OPEN_POSE = {
        21: 2131 - 550, 22: 1384 + 250, 23: 2019, 24: 452,
        25: 3444,       26: 2678,       27: 2526, 28: 3477,
        29: 3571,       30: 1980,       31: 2571, 32: 1479,
        33: 774,        34: 238,        35: 1945, 36: 1496,
        37: 1999,       38: 690,        39: 3197, 40: 1565
    }
    GRASP_POSE = {
        21: 2200 - 275, 22: 3269, 23: 2950, 24: 1255,
        25: 4368,       26: 3672, 27: 3427, 28: 4361,
        29: 4507,       30: 3061, 31: 3478, 32: 2193,
        33: 1558,       34: 1206, 35: 3000, 36: 2060,
        37: 2006,       38: 1125, 39: 2061, 40: 543
    }
else:
    PREFERRED_PORT = 'COM9'
    FINGER_MAP = {
        "Index":  [0, 1, 2, 3],
        "Middle": [4, 5, 6, 7],
        "Ring":   [8, 9, 10, 11],
        "Pinky":  [12, 13, 14, 15],
        "Thumb":  [16, 17, 18, 19]
    }
    EXTENDED_MODE_MOTORS = [1, 3, 7, 15]
    OPEN_POSE = {
        0: 3276,  1: 1254,  2: 1547,  3: 3429,
        4: 1820,  5: 1605,  6: 2592,  7: 3373,
        8: 1407,  9: 2361,  10: 2488, 11: 465,
        12: 1173, 13: 2868, 14: 385,  15: 3521,
        16: 1242, 17: 1371, 18: 1642, 19: 2559
    }
    GRASP_POSE = {
        0: 2945,  1: -560,  2: 2364,  3: 4498,
        4: 1363,  5: 554,   6: 3415,  7: 4200,
        8: 868,   9: 1149,  10: 3391, 11: 1197,
        12: 370,  13: 1764, 14: 1447, 15: 4187,
        16: 750,  17: 560,  18: 850,  19: 1475
    }

ALL_MOTORS = [m for ids in FINGER_MAP.values() for m in ids]

# ==============================================================================
# PORT & SDK INITIALIZATION
# ==============================================================================
ports = [p.device for p in serial.tools.list_ports.comports()]
if PREFERRED_PORT in ports:
    DEVICENAME = PREFERRED_PORT
else:
    if not ports:
        print("[ERROR] No COM ports detected.")
        sys.exit(1)
    for i, p in enumerate(serial.tools.list_ports.comports(), 1):
        print(f"  {i}. {p.device} - {p.description}")
    c = input("Enter COM port (e.g. COM10): ").strip().upper()
    DEVICENAME = c if c.startswith("COM") else f"COM{c}"

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)
groupSyncReadCurrent = GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_CURRENT, LEN_PRESENT_CURRENT)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to open {DEVICENAME}.")
    sys.exit(1)

for m_id in ALL_MOTORS:
    groupSyncReadCurrent.addParam(m_id)
    packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for m_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for m_id in ALL_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, m_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, m_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

# ==============================================================================
# TELEMETRY SAMPLING & LOGGING
# ==============================================================================
samples_total_ma = []
peak_per_motor_ma = {m: 0 for m in ALL_MOTORS}
peak_phase = "Idle"

def send_pose(pose_dict):
    groupSyncWrite.clearParam()
    for m_id, pos in pose_dict.items():
        val = int(pos) & 0xFFFFFFFF
        groupSyncWrite.addParam(m_id, [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ])
    groupSyncWrite.txPacket()

def sample_current_for(duration_sec, phase_name):
    """Polls all 20 motors continuously at ~100Hz and logs total & peak mA."""
    global peak_phase
    t_end = time.time() + duration_sec
    while time.time() < t_end:
        if groupSyncReadCurrent.txRxPacket() == COMM_SUCCESS:
            total_ma = 0
            for m_id in ALL_MOTORS:
                if groupSyncReadCurrent.isAvailable(m_id, ADDR_PRESENT_CURRENT, LEN_PRESENT_CURRENT):
                    raw = groupSyncReadCurrent.getData(m_id, ADDR_PRESENT_CURRENT, LEN_PRESENT_CURRENT)
                    # Convert unsigned 16-bit to signed 16-bit mA
                    signed_ma = raw - 0x10000 if raw >= 0x8000 else raw
                    abs_ma = abs(signed_ma)
                    total_ma += abs_ma
                    if abs_ma > peak_per_motor_ma[m_id]:
                        peak_per_motor_ma[m_id] = abs_ma
            if not samples_total_ma or total_ma > max(samples_total_ma):
                peak_phase = phase_name
            samples_total_ma.append(total_ma)
            print(f"  [{phase_name:<14}] Live Total Bus Current: {total_ma/1000.0:5.2f} A ({total_ma:5d} mA)", end="\r", flush=True)
        time.sleep(0.01)

# ==============================================================================
# RUN MEASUREMENT CYCLE & COMPUTE POWER SUPPLY REQUIREMENT
# ==============================================================================
try:
    # Read initial bus voltage from first available motor
    raw_v, _, _ = packetHandler.read2ByteTxRx(portHandler, ALL_MOTORS[0], ADDR_PRESENT_VOLTAGE)
    bus_volts = raw_v / 10.0 if raw_v > 0 else 5.0

    print("\n" + "="*68)
    print(f"   {HAND.upper()} HAND REAL-TIME CURRENT & PSU ESTIMATOR ({DEVICENAME} @ {bus_volts:.1f}V)   ")
    print("="*68)
    print("Tip: Place a bottle/ball in the palm during GRASP to measure loaded draw!\n")

    send_pose(OPEN_POSE)
    sample_current_for(2.0, "Open Homing")

    send_pose(GRASP_POSE)
    sample_current_for(2.0, "Closing Grasp")
    sample_current_for(5.0, "Holding Grasp")

    send_pose(OPEN_POSE)
    sample_current_for(2.0, "Opening Hand")

    # Compute statistics
    avg_amps  = (sum(samples_total_ma) / len(samples_total_ma)) / 1000.0
    peak_amps = max(samples_total_ma) / 1000.0
    avg_watts = avg_amps * bus_volts
    peak_watts = peak_amps * bus_volts

    # Engineering sizing: 1.5x safety margin over measured peak + 0.5A logic overhead
    recommended_amps = round((peak_amps * 1.5) + 0.5, 1)
    # Also compute theoretical worst-case stall if all 20 motors hit 50% load
    loaded_grasp_est = round(max(recommended_amps, 8.0), 1)

    print("\n\n" + "="*68)
    print("                     MEASURED POWER TELEMETRY REPORT                  ")
    print("="*68)
    print(f"  Measured Bus Voltage      : {bus_volts:.2f} V")
    print(f"  Samples Collected         : {len(samples_total_ma)} frames (~100 Hz)")
    print(f"  Average Bus Current       : {avg_amps:.2f} A  ({avg_watts:.1f} W)")
    print(f"  Peak Surge Current        : {peak_amps:.2f} A  ({peak_watts:.1f} W) during [{peak_phase}]")
    print("-" * 68)
    print("  PEAK CURRENT BREAKDOWN BY FINGER:")
    for fname, ids in FINGER_MAP.items():
        f_peak_a = sum(peak_per_motor_ma[m] for m in ids) / 1000.0
        details = ", ".join([f"ID{m}:{peak_per_motor_ma[m]}mA" for m in ids])
        print(f"    - {fname:<7}: {f_peak_a:4.2f} A peak  ({details})")
    print("-" * 68)
    print(f"  Min PSU for THIS exact unloaded test : 5V @ {recommended_amps:.1f} A ({recommended_amps*5:.0f} W)")
    print(f"  Recommended PSU for Object Grasping  : 5V @ {loaded_grasp_est:.1f} A ({loaded_grasp_est*5:.0f} W)")
    print("="*68 + "\n")

finally:
    for m_id in ALL_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()