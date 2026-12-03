import sys
import time
import math
import serial.tools.list_ports
from dynamixel_sdk import *

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM10'  # Auto-prompts with port menu if not found
BAUDRATE         = 4000000
PROTOCOL_VERSION = 2.0

# Motor ID Assignments (Left Hand: IDs 21 to 40)
LEFT_INDEX_MOTORS  = [21, 22, 23, 24]
LEFT_MIDDLE_MOTORS = [25, 26, 27, 28]
LEFT_RING_MOTORS   = [29, 30, 31, 32]
LEFT_PINKY_MOTORS  = [33, 34, 35, 36]
LEFT_THUMB_MOTORS  = [37, 38, 39, 40]

ALL_LEFT_MOTORS = (
    LEFT_INDEX_MOTORS + LEFT_MIDDLE_MOTORS +
    LEFT_RING_MOTORS + LEFT_PINKY_MOTORS + LEFT_THUMB_MOTORS
)

# Motors exceeding 4095 ticks requiring Extended Position Control Mode (Mode 4)
EXTENDED_MODE_MOTORS = [25, 30, 34, 37]

# Control Table Addresses (Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION    = 116

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

DEFAULT_VELOCITY = 85
DEFAULT_ACCEL    = 28

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Left Index Finger (IDs 21-24)
LEFT_INDEX_MCP_NEUTRAL  = (933, 733)
LEFT_INDEX_MCP_BACKWARD = (1945, 1759)
LEFT_INDEX_PIP          = {'extend': 1963, 'flex': 3097}
LEFT_INDEX_DIP          = {'extend': 541,  'flex': 991}

# 2. Left Middle Finger (IDs 25-28)
LEFT_MIDDLE_MCP_NEUTRAL  = (3503, 2661)
LEFT_MIDDLE_MCP_BACKWARD = (4427, 3623)
LEFT_MIDDLE_PIP          = {'extend': 2555, 'flex': 3529}
LEFT_MIDDLE_DIP          = {'extend': 3496, 'flex': 4075}

# 3. Left Ring Finger (IDs 29-32)
LEFT_RING_MCP_NEUTRAL  = (1085, 4020)
LEFT_RING_MCP_BACKWARD = (2014, 5058)
LEFT_RING_PIP          = {'extend': 2542, 'flex': 3510}
LEFT_RING_DIP          = {'extend': 1559, 'flex': 2150}

# 4. Left Pinky Finger (IDs 33-36)
LEFT_PINKY_MCP_NEUTRAL  = (1740, 3856)
LEFT_PINKY_MCP_BACKWARD = (2631, 4794)
LEFT_PINKY_PIP          = {'extend': 2005, 'flex': 3031}
LEFT_PINKY_DIP          = {'extend': 1533, 'flex': 2069}

# 5. Left Thumb Finger (IDs 37-40)
LEFT_THUMB_MCP_NEUTRAL  = (3695, 2553)
LEFT_THUMB_MCP_FORWARD  = (4424, 3383)
LEFT_THUMB_MCP_BACKWARD = (3996, 2669)
LEFT_THUMB_PIP          = {'extend': 3008, 'flex': 3714}
LEFT_THUMB_DIP          = {'extend': 1503, 'flex': 314}

FINGERS = {
    "Index": {
        "ids": LEFT_INDEX_MOTORS,
        "open":  [LEFT_INDEX_MCP_NEUTRAL[0],  LEFT_INDEX_MCP_NEUTRAL[1],  LEFT_INDEX_PIP['extend'], LEFT_INDEX_DIP['extend']],
        "close": [LEFT_INDEX_MCP_BACKWARD[0], LEFT_INDEX_MCP_BACKWARD[1], LEFT_INDEX_PIP['flex'],   LEFT_INDEX_DIP['flex']]
    },
    "Middle": {
        "ids": LEFT_MIDDLE_MOTORS,
        "open":  [LEFT_MIDDLE_MCP_NEUTRAL[0],  LEFT_MIDDLE_MCP_NEUTRAL[1],  LEFT_MIDDLE_PIP['extend'], LEFT_MIDDLE_DIP['extend']],
        "close": [LEFT_MIDDLE_MCP_BACKWARD[0], LEFT_MIDDLE_MCP_BACKWARD[1], LEFT_MIDDLE_PIP['flex'],   LEFT_MIDDLE_DIP['flex']]
    },
    "Ring": {
        "ids": LEFT_RING_MOTORS,
        "open":  [LEFT_RING_MCP_NEUTRAL[0],  LEFT_RING_MCP_NEUTRAL[1],  LEFT_RING_PIP['extend'], LEFT_RING_DIP['extend']],
        "close": [LEFT_RING_MCP_BACKWARD[0], LEFT_RING_MCP_BACKWARD[1], LEFT_RING_PIP['flex'],   LEFT_RING_DIP['flex']]
    },
    "Pinky": {
        "ids": LEFT_PINKY_MOTORS,
        "open":  [LEFT_PINKY_MCP_NEUTRAL[0],  LEFT_PINKY_MCP_NEUTRAL[1],  LEFT_PINKY_PIP['extend'], LEFT_PINKY_DIP['extend']],
        "close": [LEFT_PINKY_MCP_BACKWARD[0], LEFT_PINKY_MCP_BACKWARD[1], LEFT_PINKY_PIP['flex'],   LEFT_PINKY_DIP['flex']]
    },
    "Thumb": {
        "ids": LEFT_THUMB_MOTORS,
        "open":  [LEFT_THUMB_MCP_NEUTRAL[0], LEFT_THUMB_MCP_NEUTRAL[1], LEFT_THUMB_PIP['extend'], LEFT_THUMB_DIP['extend']],
        "close": [LEFT_THUMB_MCP_FORWARD[0], LEFT_THUMB_MCP_FORWARD[1], LEFT_THUMB_PIP['flex'],   LEFT_THUMB_DIP['flex']]
    }
}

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
    choice = input("\nEnter COM port name (e.g. COM9): ").strip().upper()
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}"

# ==============================================================================
# HARDWARE INITIALIZATION & BUS SETUP
# ==============================================================================
portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
    print(f"[ERROR] Failed to initialize port {DEVICENAME} at {BAUDRATE} bps.")
    sys.exit(1)

def set_bus_dynamics(velocity, accel):
    """Updates Profile Velocity & Acceleration across all 20 motors."""
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, accel)
        packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, velocity)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# CORE HELPERS
# ==============================================================================
def sync_write_motors(targets):
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos) & 0xFFFFFFFF
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def lerp(a, b, t):
    return int(round(a + t * (b - a)))

def set_pose_ratios(ratios_dict):
    """Sets each finger to a curl ratio between 0.0 (open) and 1.0 (closed)."""
    targets = {}
    for name, ratio in ratios_dict.items():
        data = FINGERS[name]
        for m_id, o_pos, c_pos in zip(data["ids"], data["open"], data["close"]):
            targets[m_id] = lerp(o_pos, c_pos, ratio)
    sync_write_motors(targets)

def set_all_open():
    set_pose_ratios({"Index": 0.0, "Middle": 0.0, "Ring": 0.0, "Pinky": 0.0, "Thumb": 0.0})

# ==============================================================================
# PERFORMANCE 1: SEQUENTIAL COUNTING (1 -> 2 -> 3 -> 4 -> 5)
# ==============================================================================
def performance_count_one_to_five():
    print("\n[PERFORMANCE 1] Counting 1 -> 2 -> 3 -> 4 -> 5...")
    # Start in a closed fist
    set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    time.sleep(1.3)

    count_order = ["Index", "Middle", "Ring", "Pinky", "Thumb"]
    for idx, name in enumerate(count_order, start=1):
        print(f"  -> Count {idx}: Extending {name}")
        data = FINGERS[name]
        sync_write_motors(dict(zip(data["ids"], data["open"])))
        time.sleep(0.75)

    time.sleep(0.8)

# ==============================================================================
# PERFORMANCE 2: CONTINUOUS 40Hz SINUSOIDAL FINGER UNDULATION
# ==============================================================================
def performance_sine_wave_ripple(duration_sec=5.5):
    print(f"\n[PERFORMANCE 2] Continuous Sinusoidal Finger Undulation ({duration_sec:.1f}s)...")
    # Raise speed cap slightly so motors track the 40Hz trajectory smoothly
    set_bus_dynamics(velocity=140, accel=50)

    finger_list = ["Index", "Middle", "Ring", "Pinky"]
    phase_step = math.pi / 3.0   # 60-degree phase lag between adjacent fingers
    freq_hz = 0.65               # Wave cycles per second

    t_start = time.time()
    while (time.time() - t_start) < duration_sec:
        elapsed = time.time() - t_start
        ratios = {"Thumb": 0.15}  # Keep thumb slightly poised out of the way
        for i, name in enumerate(finger_list):
            # Smoothly oscillate curl ratio between 0.05 (open) and 0.85 (curled)
            wave = 0.5 * (1.0 - math.cos(2.0 * math.pi * freq_hz * elapsed - i * phase_step))
            ratios[name] = 0.05 + 0.80 * wave
        set_pose_ratios(ratios)
        time.sleep(0.025)  # ~40 Hz streaming update rate

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# PERFORMANCE 3: IN-HAND CYLINDER ROLL / FINGER GAITING
# ==============================================================================
def performance_finger_gaiting(cycles=3):
    print("\n[PERFORMANCE 3] In-Hand Object Roll / Alternating Finger Gaiting...")
    # Thumb opposes across palm to cradle an object while pairs alternate
    for c in range(1, cycles + 1):
        print(f"  -> Gait Cycle {c}/{cycles}: Pair A (Index + Ring) -> Pair B (Middle + Pinky)")
        set_pose_ratios({
            "Thumb":  0.75,
            "Index":  0.80,
            "Middle": 0.25,
            "Ring":   0.80,
            "Pinky":  0.25
        })
        time.sleep(0.65)

        set_pose_ratios({
            "Thumb":  0.75,
            "Index":  0.25,
            "Middle": 0.80,
            "Ring":   0.25,
            "Pinky":  0.80
        })
        time.sleep(0.65)

    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# PERFORMANCE 4: LATERAL KEY PINCH (CREDIT CARD / KEY GRIP)
# ==============================================================================
def performance_lateral_key_pinch(hold_sec=2.5):
    print("\n[PERFORMANCE 4] Lateral Key Pinch (Thumb Pad vs. Index Side)...")
    # Step 1: Curl the 4 fingers into a compact shelf first so Thumb lands on top
    set_pose_ratios({"Index": 0.85, "Middle": 0.90, "Ring": 0.95, "Pinky": 0.95, "Thumb": 0.0})
    time.sleep(0.9)

    # Step 2: Press Thumb MCP forward + moderate flexion onto the side of Index PIP
    sync_write_motors({
        37: lerp(LEFT_THUMB_MCP_NEUTRAL[0], LEFT_THUMB_MCP_FORWARD[0], 0.85),
        38: lerp(LEFT_THUMB_MCP_NEUTRAL[1], LEFT_THUMB_MCP_FORWARD[1], 0.85),
        39: lerp(LEFT_THUMB_PIP['extend'], LEFT_THUMB_PIP['flex'], 0.35),
        40: lerp(LEFT_THUMB_DIP['extend'], LEFT_THUMB_DIP['flex'], 0.40)
    })
    time.sleep(hold_sec)

    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# PERFORMANCE 5: SPIDER-MAN WEB-SHOOTER ("THWIP!")
# ==============================================================================
def performance_web_shooter(hold_sec=2.2):
    print("\n[PERFORMANCE 5] Spider-Man Web-Shooter Pose...")
    set_bus_dynamics(velocity=130, accel=45)
    targets = {}
    # Index & Pinky straight; Thumb flared outward/backward
    for name in ["Index", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
    targets.update({
        37: LEFT_THUMB_MCP_BACKWARD[0],
        38: LEFT_THUMB_MCP_BACKWARD[1],
        39: LEFT_THUMB_PIP['extend'],
        40: LEFT_THUMB_DIP['extend']
    })
    # Middle & Ring snapped tightly into palm
    for name in ["Middle", "Ring"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["close"])))

    sync_write_motors(targets)
    time.sleep(hold_sec)

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.2)

# ==============================================================================
# PERFORMANCE 6: TENSION FIST -> STARBURST FINALE
# ==============================================================================
def performance_starburst_finale():
    print("\n[PERFORMANCE 6] Finale: Tight Power Fist -> Snappy Starburst Open!")
    # Slow, dramatic squeeze into a tight fist
    set_bus_dynamics(velocity=55, accel=18)
    set_pose_ratios({"Index": 1.0, "Middle": 1.0, "Ring": 1.0, "Pinky": 1.0, "Thumb": 1.0})
    time.sleep(1.8)

    # Fast, crisp starburst release (Thumb flared outward, all fingers straight)
    set_bus_dynamics(velocity=160, accel=60)
    targets = {}
    for name in ["Index", "Middle", "Ring", "Pinky"]:
        targets.update(dict(zip(FINGERS[name]["ids"], FINGERS[name]["open"])))
    targets.update({
        37: LEFT_THUMB_MCP_BACKWARD[0],
        38: LEFT_THUMB_MCP_BACKWARD[1],
        39: LEFT_THUMB_PIP['extend'],
        40: LEFT_THUMB_DIP['extend']
    })
    sync_write_motors(targets)
    time.sleep(1.8)

    set_bus_dynamics(DEFAULT_VELOCITY, DEFAULT_ACCEL)
    set_all_open()
    time.sleep(1.0)

# ==============================================================================
# MAIN EXECUTION
# ==============================================================================
try:
    print("\n==================================================================")
    print("    LEFT HAND (IDs 21-40) - DYNAMIC PERFORMANCE SHOWCASE          ")
    print("==================================================================")

    print("\n[INIT] Homing all 20 motors to Open Neutral...")
    set_all_open()
    time.sleep(1.8)

    performance_count_one_to_five()
    performance_sine_wave_ripple(duration_sec=5.5)
    performance_finger_gaiting(cycles=3)
    performance_lateral_key_pinch(hold_sec=2.5)
    performance_web_shooter(hold_sec=2.2)
    performance_starburst_finale()

    print("\n--- All Left Hand Performances Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 21-40 and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")