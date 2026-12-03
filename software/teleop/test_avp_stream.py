import time
import numpy as np
from avp_stream import VisionProStreamer

# Replace with your Vision Pro Local Network IP or 7-character Room Code ("ABC-1234")
AVP_TARGET = "YOUR_AVP_IP"

print(f"Connecting to Vision Pro at {AVP_TARGET}...")
streamer = VisionProStreamer(ip=AVP_TARGET)
print("Connected! Waiting for hand frames (Ctrl+C to stop)...")

try:
    while True:
        latest = streamer.get_latest()
        r_f = np.asarray(latest["right_fingers"])
        l_f = np.asarray(latest["left_fingers"])

        r_active = np.linalg.norm(r_f[9, :3, 3]) > 1e-4
        l_active = np.linalg.norm(l_f[9, :3, 3]) > 1e-4

        print(f"Keys: {list(latest.keys())} | Right Tracked: {r_active} | Left Tracked: {l_active}")
        time.sleep(0.5)
except KeyboardInterrupt:
    print("\nStream test stopped.")
