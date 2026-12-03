import sys # This package helps us cleanly exit the program, i ub fails to open rathen than crashing it exits
import time # gives us the time ralted functions to use, like pausing ebtween and all that
import serial.tools.list_ports #package to scan usb to serial adapters, this helps us access the com9
from dynamixel_sdk import *  # imports robotis's low level sdk classes for dynamixel motor control

# ==============================================================================
# CONFIGURATION & PORT SETUP (LEFT HAND: 20x XL330 MOTORS @ 5.0V DC)
# ==============================================================================
PREFERRED_PORT   = 'COM9' # the port we are gonna check for connection
BAUDRATE         = 4000000 # 4mbps serial speed, communication we are having high baud rate for smoother communication of 20 motors
PROTOCOL_VERSION = 2.0 #Xl330 motors speak dynamixel protocol 2.0

# Motor ID Assignments (Left Hand: IDs 21 to 40)
# using dynamixel wizard software we calibrated each motor with the index value and appropriate baud rate and save it and we are allcoating number to each motor and creating a list for each finger which has 4 motors
LEFT_INDEX_MOTORS  = [21, 22, 23, 24]
LEFT_MIDDLE_MOTORS = [25, 26, 27, 28]
LEFT_RING_MOTORS   = [29, 30, 31, 32]
LEFT_PINKY_MOTORS  = [33, 34, 35, 36]
LEFT_THUMB_MOTORS  = [37, 38, 39, 40]

# this flattens all the 5 lists (5 finger) into one element so we can loop every motor during setup and shutdown
ALL_LEFT_MOTORS = (
    LEFT_INDEX_MOTORS + LEFT_MIDDLE_MOTORS +
    LEFT_RING_MOTORS + LEFT_PINKY_MOTORS + LEFT_THUMB_MOTORS
)

# Standard dynamixel position control(one of the mode to control) accepts encoder ticks between 0 and 4095 which is 0 to 360 degree, but during calibration we found out that few motors crossed past 4095 so we flag them seperately to switch them to extended postion mode(mode4)
# Motors exceeding 4095 ticks that require Extended Position Control Mode (Mode 4)
EXTENDED_MODE_MOTORS = [25, 28, 29]

# Control Table Addresses (Protocol 2.0)
# The Dynamixel motor's control table like a grid numbered mailboxed stored inside motors micrtocontroller, coz python sends raw number back and forth, so the manufacturer assigned a permanent mailbox to every single setting ans sensor inside the motor
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PROFILE_ACCEL    = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION   = 116

LEN_GOAL_POSITION     = 4
TORQUE_ENABLE         = 1
TORQUE_DISABLE        = 0
POSITION_CONTROL_MODE = 3
EXT_POSITION_MODE     = 4

SLOW_VELOCITY = 60   # Synchronized close/open speed
SMOOTH_ACCEL  = 20   # Soft S-curve acceleration

# Hold duration in closed fist position (seconds)
HOLD_CLOSED_SECONDS = 10.0

# ==============================================================================
# INDEX MCP SIDE-LEAN COMPENSATION
# ==============================================================================
INDEX_MCP_21_TRIM = -550
INDEX_MCP_22_TRIM = +250

# ==============================================================================
# VERIFIED LEFT HAND CALIBRATION VALUES
# ==============================================================================
# 1. Left Index Finger (IDs 21-24)
LEFT_INDEX_MCP_NEUTRAL  = (2131 + INDEX_MCP_21_TRIM, 1384 + INDEX_MCP_22_TRIM)
LEFT_INDEX_MCP_BACKWARD = (2200 + int(INDEX_MCP_21_TRIM * 0.5), 3269)
LEFT_INDEX_PIP          = {'extend': 2019, 'flex': 2950}
LEFT_INDEX_DIP          = {'extend': 452,  'flex': 1255}

# 2. Left Middle Finger (IDs 25-28) - Motors 25 & 28 use Mode 4
LEFT_MIDDLE_MCP_NEUTRAL  = (3444, 2678)
LEFT_MIDDLE_MCP_BACKWARD = (4368, 3672)
LEFT_MIDDLE_PIP          = {'extend': 2526, 'flex': 3427}
LEFT_MIDDLE_DIP          = {'extend': 3477, 'flex': 4361}

# 3. Left Ring Finger (IDs 29-32) - Motor 29 uses Mode 4
LEFT_RING_MCP_NEUTRAL  = (3571, 1980)
LEFT_RING_MCP_BACKWARD = (4507, 3061)
LEFT_RING_PIP          = {'extend': 2571, 'flex': 3478}
LEFT_RING_DIP          = {'extend': 1479, 'flex': 2193}

# 4. Left Pinky Finger (IDs 33-36)
LEFT_PINKY_MCP_NEUTRAL  = (774, 238)
LEFT_PINKY_MCP_BACKWARD = (1558, 1206)
LEFT_PINKY_PIP          = {'extend': 1945, 'flex': 3000}
LEFT_PINKY_DIP          = {'extend': 1496, 'flex': 2060}

# 5. Left Thumb Finger (IDs 37-40)
LEFT_THUMB_MCP_NEUTRAL  = (1999, 690)
LEFT_THUMB_MCP_FORWARD  = (2006, 1125)
LEFT_THUMB_MCP_BACKWARD = (1998, 527)
LEFT_THUMB_PIP          = {'extend': 3197, 'flex': 2061}
LEFT_THUMB_DIP          = {'extend': 1565, 'flex': 543}

# ==============================================================================
# AUTO-DETECT / SELECT ACTIVE COM PORT
# ==============================================================================
# the single line below is called list comprehension in python, it i s a compact one line shortcut for a for loop that builds a lits
# serial is the pyserial library we imported in the start
# .tools.list_ ports is a sub module inside pyserial dedicated to scanning your pc's hardware ports.
# .comports() is a function that queries windows device manager and returns a lis of listPortInfo objects, one object for each com port currently plugged in
# Each ListPortInfo objects isnt a string, its a mini container holding multiple attributes about the hardware device
# p.deive hold the port nae string  so the for p in goes through the list and p holds current onject the p.device only says port name omitting other information
available_ports = [p.device for p in serial.tools.list_ports.comports()]


if PREFERRED_PORT in available_ports: # the in keyword checks wether string 'com9' exiss in list and says true or fals
    DEVICENAME = PREFERRED_PORT # if true it assigne it to devicename
else: # it comes to else when it is false
    print(f"\n[WARNING] Preferred port '{PREFERRED_PORT}' not found.") # the f before the quotes make it an f string which lets python inject the value of  preferred port inside text \n drop one blank  line
    if not available_ports: # it is like asking wether all the ports are completely empty an empty list
        print("[ERROR] No serial/USB COM ports detected!")
        sys.exit(1) #it exits without crashing out
    for idx, p in enumerate(serial.tools.list_ports.comports(), start=1): # it wraps around the list of ListPortInfo object and pairs every itme in the list starting atr1 insted of default 0
        print(f"  {idx}. {p.device} - {p.description}") # prints one formatted menu line per port using a s tring combing the counter(idx) the port name(p.device) and the description fo that 
    choice = input("\nEnter COM port name (e.g. COM10): ").strip().upper() # the input function pauses the code and waits for user input and prints the message the strip function removes any accedintal space if i type and the upper converts everything i type to upper case
    DEVICENAME = choice if choice.startswith("COM") else f"COM{choice}" # this is a ternary expression(one line if else statement)
# the previous like checks what i typed that i saved in choice if choice i typed is(eg com9) it takes com9 if i type just the fumber it adds the string com and considers it as com9
# ==============================================================================
# HARDWARE INITIALIZATION & BUS SETUP
# ==============================================================================
portHandler = PortHandler(DEVICENAME) # this creates an instance(object) to the SDK's porthandler class bound to Devicename('com9').
packetHandler = PacketHandler(PROTOCOL_VERSION) 
groupSyncWrite = GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION) # creates a dedicated batch sender object specifically locked on to address 116 and payload size of 4 bytes, we pass it port handler and packet handler so later sync_write_motors can pack all 20 motors target into one simultaneous broadcast packet.

if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE): 
# porthandler.openPort() tells windows to claim and open the serial port('com9). it return true if successfull and false if the port is unplugged or accessed by some other prohram like (dynakixel wizard)
#porthandler.setbaudrate() configures the ftdi chip inside the u2d2 controller to clock the bites at 4,000,000 bps
    print(f"[ERROR] Failed to initialize port {DEVICENAME} at {BAUDRATE} bps.") # prints the exact pirt name and baud rate that faile so ill know wether it is port lock or baudr rate mismatch
    sys.exit(1) #aborts scripts and exits

for dxl_id in ALL_LEFT_MOTORS: # stats a loop iterates one by one through every motor in that 20 element list while storing the current motor in in dxlId
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE) # sends a 1 byte wire packet(tx transmit) and waits for motors stats ackowledgement packet(re recieve) before moving on, writes 0(torque disable) into address 64( addr_torque_enable) on motor dxl_id
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE)

for dxl_id in EXTENDED_MODE_MOTORS:
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_OPERATING_MODE, EXT_POSITION_MODE)

for dxl_id in ALL_LEFT_MOTORS:
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_ACCEL, SMOOTH_ACCEL)
    packetHandler.write4ByteTxRx(portHandler, dxl_id, ADDR_PROFILE_VELOCITY, SLOW_VELOCITY)
    packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE)

time.sleep(0.5)

# ==============================================================================
# SYNCHRONIZED 20-MOTOR POSE HELPER
# ==============================================================================
def sync_write_motors(targets):
    """Dispatches a single GroupSyncWrite packet to move target motors simultaneously."""
    groupSyncWrite.clearParam()
    for dxl_id, goal_pos in targets.items():
        val = int(goal_pos)
        param = [
            DXL_LOBYTE(DXL_LOWORD(val)), DXL_HIBYTE(DXL_LOWORD(val)),
            DXL_LOBYTE(DXL_HIWORD(val)), DXL_HIBYTE(DXL_HIWORD(val))
        ]
        groupSyncWrite.addParam(dxl_id, param)
    groupSyncWrite.txPacket()

def set_all_fingers_open():
    """Opens all 5 fingers simultaneously to the straight neutral baseline."""
    sync_write_motors({
        # Index (21-24)
        21: LEFT_INDEX_MCP_NEUTRAL[0],  22: LEFT_INDEX_MCP_NEUTRAL[1],
        23: LEFT_INDEX_PIP['extend'],   24: LEFT_INDEX_DIP['extend'],
        # Middle (25-28)
        25: LEFT_MIDDLE_MCP_NEUTRAL[0], 26: LEFT_MIDDLE_MCP_NEUTRAL[1],
        27: LEFT_MIDDLE_PIP['extend'],  28: LEFT_MIDDLE_DIP['extend'],
        # Ring (29-32)
        29: LEFT_RING_MCP_NEUTRAL[0],   30: LEFT_RING_MCP_NEUTRAL[1],
        31: LEFT_RING_PIP['extend'],    32: LEFT_RING_DIP['extend'],
        # Pinky (33-36)
        33: LEFT_PINKY_MCP_NEUTRAL[0],  34: LEFT_PINKY_MCP_NEUTRAL[1],
        35: LEFT_PINKY_PIP['extend'],   36: LEFT_PINKY_DIP['extend'],
        # Thumb (37-40)
        37: LEFT_THUMB_MCP_NEUTRAL[0],  38: LEFT_THUMB_MCP_NEUTRAL[1],
        39: LEFT_THUMB_PIP['extend'],   40: LEFT_THUMB_DIP['extend']
    })

def close_and_hold_all_fingers(hold_seconds=10.0):
    """Closes all 5 fingers simultaneously and holds the closed fist for `hold_seconds`."""
    # Stage 1: Flex all MCP base joints together & position Thumb forward for opposition
    print("  -> [STAGE 1/2] Flexing all MCP base joints & opposing Thumb...")
    sync_write_motors({
        21: LEFT_INDEX_MCP_BACKWARD[0],  22: LEFT_INDEX_MCP_BACKWARD[1],
        25: LEFT_MIDDLE_MCP_BACKWARD[0], 26: LEFT_MIDDLE_MCP_BACKWARD[1],
        29: LEFT_RING_MCP_BACKWARD[0],   30: LEFT_RING_MCP_BACKWARD[1],
        33: LEFT_PINKY_MCP_BACKWARD[0],  34: LEFT_PINKY_MCP_BACKWARD[1],
        37: LEFT_THUMB_MCP_FORWARD[0],   38: LEFT_THUMB_MCP_FORWARD[1]
    })
    time.sleep(1.1)

    # Stage 2: Curl all PIP and DIP joints together into a full closed fist
    print("  -> [STAGE 2/2] Curling all PIP & DIP joints into closed fist...")
    sync_write_motors({
        23: LEFT_INDEX_PIP['flex'],  24: LEFT_INDEX_DIP['flex'],
        27: LEFT_MIDDLE_PIP['flex'], 28: LEFT_MIDDLE_DIP['flex'],
        31: LEFT_RING_PIP['flex'],   32: LEFT_RING_DIP['flex'],
        35: LEFT_PINKY_PIP['flex'],  36: LEFT_PINKY_DIP['flex'],
        39: LEFT_THUMB_PIP['flex'],  40: LEFT_THUMB_DIP['flex']
    })

    # Hold closed position with live countdown
    print(f"\n  [HOLDING CLOSED FIST FOR {int(hold_seconds)} SECONDS]")
    for remaining in range(int(hold_seconds), 0, -1):
        print(f"    Holding closed... {remaining:2d}s remaining", end="\r", flush=True)
        time.sleep(1.0)
    print("    Hold complete!                    ")

def open_all_fingers_together():
    """Opens all 5 fingers simultaneously while preventing Index MCP side-lean."""
    # Stage 1: Extend all PIP & DIP joints together first to unload distal tendon drag
    print("  -> [STAGE 1/2] Extending all PIP & DIP joints together...")
    sync_write_motors({
        23: LEFT_INDEX_PIP['extend'],  24: LEFT_INDEX_DIP['extend'],
        27: LEFT_MIDDLE_PIP['extend'], 28: LEFT_MIDDLE_DIP['extend'],
        31: LEFT_RING_PIP['extend'],   32: LEFT_RING_DIP['extend'],
        35: LEFT_PINKY_PIP['extend'],  36: LEFT_PINKY_DIP['extend'],
        39: LEFT_THUMB_PIP['extend'],  40: LEFT_THUMB_DIP['extend']
    })
    time.sleep(0.9)

    # Pre-tension Motor 21 slightly ahead of Motor 22 so Index tracks straight
    sync_write_motors({
        21: LEFT_INDEX_MCP_NEUTRAL[0],
        22: LEFT_INDEX_MCP_BACKWARD[1]
    })
    time.sleep(0.35)

    # Stage 2: Return all 20 motors together to full straight neutral baseline
    print("  -> [STAGE 2/2] Returning all MCP joints together to Open Home...")
    set_all_fingers_open()
    time.sleep(1.5)

# ==============================================================================
# MAIN EXECUTION: CLOSE -> HOLD 10s -> OPEN
# ==============================================================================
try:
    print("\n==================================================================")
    print("   LEFT HAND (IDs 21-40) - CLOSE, HOLD 10 SECONDS & OPEN          ")
    print("==================================================================")

    print("\n[1/3] Homing all 20 motors to Open Neutral...")
    set_all_fingers_open()
    time.sleep(2.0)

    print("\n[2/3] Closing ALL fingers together and holding for 10 seconds...")
    close_and_hold_all_fingers(HOLD_CLOSED_SECONDS)

    print("\n[3/3] Opening ALL fingers together...")
    open_all_fingers_together()

    print("\n--- Close -> 10s Hold -> Open Cycle Complete ---")

except KeyboardInterrupt:
    print("\n[WARNING] Execution stopped by user.")

finally:
    print("\nDisabling torque across Motors 21-40 and closing port...")
    for dxl_id in ALL_LEFT_MOTORS:
        packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
    portHandler.closePort()
    print(f"Port {DEVICENAME} closed safely.")