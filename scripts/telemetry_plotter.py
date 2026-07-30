import socket
import json
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

UDP_IP = "127.0.0.1"
UDP_PORT = 5555

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
sock.setblocking(False)

time_data = []
pitch_data = []
m1_data = []
m2_data = []
jitter_data = []

fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(8, 8))
fig.suptitle("FreeRTOS Flight Controller - SITL & Jitter Analysis", fontsize=14)

def update(frame):
    while True:
        try:
            data, _ = sock.recvfrom(1024)
            payload = json.loads(data.decode('utf-8'))

            time_data.append(payload["time_ms"] / 1000.0)
            pitch_data.append(payload["pitch"])
            m1_data.append(payload["m1"])
            m2_data.append(payload["m2"])
            jitter_data.append(payload["jitter"])

            if len(time_data) > 100:
                time_data.pop(0)
                pitch_data.pop(0)
                m1_data.pop(0)
                m2_data.pop(0)
                jitter_data.pop(0)
        except (BlockingIOError, json.JSONDecodeError):
            break

    if time_data:
        # Plot 1: Pitch Angle
        ax1.clear()
        ax1.plot(time_data, pitch_data, 'b-', label="Estimated Pitch (deg)")
        ax1.axhline(0, color='r', linestyle='--', label="Target (0 deg)")
        ax1.set_ylabel("Angle (deg)")
        ax1.legend(loc="upper right")
        ax1.grid(True)

        # Plot 2: Motors
        ax2.clear()
        ax2.plot(time_data, m1_data, 'g-', label="Motor 1 (Front)")
        ax2.plot(time_data, m2_data, 'm-', label="Motor 2 (Rear)")
        ax2.set_ylabel("Thrust (%)")
        ax2.legend(loc="upper right")
        ax2.grid(True)

        # Plot 3: Execution Jitter
        ax3.clear()
        ax3.plot(time_data, jitter_data, 'r-', label="Max Loop Jitter (us)")
        ax3.set_xlabel("Time (seconds)")
        ax3.set_ylabel("Jitter (microseconds)")
        ax3.legend(loc="upper right")
        ax3.grid(True)

ani = FuncAnimation(fig, update, interval=100)
plt.tight_layout()
plt.show()
