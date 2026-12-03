
from dynamixel_sdk import PortHandler, PacketHandler

# RAPID Hand configuration
PORT = "COM9"
BAUDRATE = 4000000
PROTOCOL_VERSION = 2.0

MOTOR_IDS = list(range(20))

port = PortHandler(PORT)
packet = PacketHandler(PROTOCOL_VERSION)

if not port.openPort():
    raise RuntimeError(f"Could not open {PORT}")

try:
    if not port.setBaudRate(BAUDRATE):
        raise RuntimeError("Could not set baud rate")

    print("Scanning RAPID Hand motors...\n")

    detected = []

    for motor_id in MOTOR_IDS:
        model, result, error = packet.ping(
            port, motor_id
        )

        if result == 0 and error == 0:
            print(f"Motor {motor_id}: Connected (Model {model})")
            detected.append(motor_id)
        else:
            print(f"Motor {motor_id}: Not detected")

    print(f"\nDetected {len(detected)}/20 motors")

finally:
    port.closePort()
