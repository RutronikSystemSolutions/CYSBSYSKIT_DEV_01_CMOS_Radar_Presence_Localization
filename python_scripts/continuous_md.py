import serial
import struct
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import time
import math
from matplotlib.path import Path
from matplotlib.patches import PathPatch

COM_PORT = "COM26"
BAUD_RATE = 2000000

# ----------------------------
# Defines (from radar configuration)
# ----------------------------
RD_RANGE_RESOLUTION_M = 0.36527864281192735
ULP_RANGE_RESOLUTION_M = 0.07817353628520499

UPDATE_INTERVAL_MS = 50
MAX_AGE_SECONDS = 5
MAX_AGE_FRAMES = MAX_AGE_SECONDS * 1000 / UPDATE_INTERVAL_MS  # Convert seconds to frames

FRAME_FORMAT = "<BIBBBfffB" # little-endian
FRAME_SIZE = struct.calcsize(FRAME_FORMAT)

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=2)

# Plot initialization
fig, ax = plt.subplots()
ax.set_xlim(0, 1000)
ax.set_ylim(-500, 500)

path = Path([[0,0],[1000,-1000],[1000,1000],[0,0]])
patch = PathPatch(path, facecolor='red', alpha=0.5)
ax.add_patch(patch)

# Data initialization
# x,y : coordinate
# z: type of the point (0: ULP, 1: RD)
x = []
y = []
z = []
age = []

scat = ax.scatter(x, y, s=10, c=z, cmap='viridis', vmin=0, vmax=1)
ax.set_title("Motion detection - Coordinate")
ax.set_xlabel("x (cm)")
ax.set_ylabel("y (cm)")
ax.set_box_aspect(1)  # Equal aspect ratio

# Stop
command = b'\x63'
ser.write(command)

# Wait a little bit
time.sleep(0.5)

# Read all
ser.read_all()

# Start
command = b'\x42'
ser.write(command)

print("Streaming has been started")
print("Range (cm); Azimuth (deg); Elevation (deg);")

# Update plot
# This is called every 50ms
def update(frame):
    num_bytes = FRAME_SIZE

    # Increment age of all points
    for i in range(len(age)):
        age[i] += 1

    update_needed = False

    # Check and remove
    while (len(age) > 0 and age[0] > MAX_AGE_FRAMES):
        x.pop(0)
        y.pop(0)
        z.pop(0)
        age.pop(0)
        update_needed = True

    # In case not enough, directly return
    if (ser.in_waiting < num_bytes):
        if update_needed:
            new_offsets = np.column_stack((x, y))
            scat.set_offsets(new_offsets)
            scat.set_array(z)

        return scat,
    
    raw_data = ser.read(num_bytes)
    if len(raw_data) != num_bytes:
        return scat,

    # Unpack the data
    header, timestamp, isr_type, range_bin, velocity_bin, magnitude, azimuth, elevation, crc = struct.unpack(FRAME_FORMAT, raw_data)

    # Check raw_data
    if (header != 0x55):
        raise ValueError(f"Invalid header: {header}")

    if (isr_type == 0x01):
        print("Magnitude ULP = ", magnitude)

    add_to_plot = True

    real_distance = 0
    if (isr_type == 0x01):  # ULP
        real_distance = range_bin * ULP_RANGE_RESOLUTION_M * 100  # cm
        if (magnitude < 0.1):
            add_to_plot = False
    elif (isr_type == 0x02):  # RD
        real_distance = range_bin * RD_RANGE_RESOLUTION_M * 100  # cm

    # Use azimuth (orientation: E plane should be horizontal)
    if (add_to_plot):
        x.append(real_distance * np.cos(math.radians(azimuth)))
        y.append(real_distance * np.sin(math.radians(azimuth)))
        z.append(isr_type - 1)  # 0 for ULP, 1 for RD
        age.append(0)  # Reset age for new point

    # Update the plot
    new_offsets = np.column_stack((x, y))
    scat.set_offsets(new_offsets)
    scat.set_array(z)

    return scat,

# Start animation
ani = animation.FuncAnimation(
    fig, update, frames=50, interval=UPDATE_INTERVAL_MS, blit=True
)

plt.grid(True)
plt.show()