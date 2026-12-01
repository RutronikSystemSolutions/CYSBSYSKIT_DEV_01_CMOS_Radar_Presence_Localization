import serial
import struct
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import time
import math

COM_PORT = "COM26"
BAUD_RATE = 2000000

PLOT_IN_METER_PER_SEC = True

# 3 antennas sampled, but display only 1
ANTENNA_COUNT = 1
SAMPLES_PER_CHIRP = 64
CHIRPS_PER_FRAME = 32

# Extract from configuration file
RD_MAX_RANGE_M = 11.437961777210123
RD_MAX_VELOCITY_MPS = 2.3869783775671705

def q0_to_float(x: int, e: int = 23) -> float:
    return float(x) / (1 << e)

# ----------------------------
# Defines
# ----------------------------
OVERHEAD_BYTES = 2  # 1 byte header + 1 byte CRC
BYTES_PER_SAMPLE = 8  # 4 bytes per sample (int32 + int32 for Real/Imag)
BIN_COUNT = SAMPLES_PER_CHIRP // 2
SAMPLES_PER_FRAME = BIN_COUNT * CHIRPS_PER_FRAME

MAX_POINTS = 10
NUM_BYTES = OVERHEAD_BYTES + SAMPLES_PER_FRAME * ANTENNA_COUNT * BYTES_PER_SAMPLE
BYTE_ORDER = "<"          # "<" = little-endian, ">" = big-endian (must match your device)

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=2)


# Plot initialization
fig, ax = plt.subplots()

# Used to have the tick centered on the pixel
pix_width = 0.5
if PLOT_IN_METER_PER_SEC:
    pix_width = (RD_MAX_VELOCITY_MPS) / CHIRPS_PER_FRAME

extent_min = 0
extent_max = CHIRPS_PER_FRAME
if PLOT_IN_METER_PER_SEC:
    extent_min = -RD_MAX_VELOCITY_MPS
    extent_max = RD_MAX_VELOCITY_MPS

im = ax.imshow(np.zeros((BIN_COUNT, CHIRPS_PER_FRAME), dtype=np.float32), 
               interpolation='none', aspect='auto', origin='lower',
               extent=[extent_min - pix_width, extent_max - pix_width, 0, RD_MAX_RANGE_M])

if PLOT_IN_METER_PER_SEC == True:
    ax.set_xlabel("Velocity (m/s)")
else:
    ax.set_xlabel("Velocity (Doppler bin)")
    
ax.set_ylabel("Range (meters)")
ax.set_title("Doppler FFT from BGT60UTR13AIP - Antenna RX1")

# Stop
command = b'\x63'
ser.write(command)

# Wait a little bit
time.sleep(1)

# Read all
ser.read_all()

# Start
# command = b'\x42'
# ser.write(command)

print("Streaming has been started")
print("Range (cm); Azimuth (deg); Elevation (deg);")

restart_required_in = -1

# Update plot
def update(frame):
    # Access to global value
    global restart_required_in

    num_bytes = NUM_BYTES

    if (restart_required_in < 0):
        restart_required_in += 1
        if (restart_required_in == 0):
            ser.read_all()
            # Start
            command = b'\x42'
            ser.write(command)
        else:
            return im,

    # In case not enough, directly return
    if (ser.in_waiting < num_bytes):
        return im,
    
    raw_data = ser.read(num_bytes)
    if len(raw_data) != num_bytes:
        return im,

    if (raw_data[0] != 0x55):
        print(f"Invalid header: {raw_data[0]}")
        # Stop
        command = b'\x63'
        ser.write(command)
        restart_required_in = -10
        return im,

    # Unpack raw bytes into a tuple of signed 32-bit integers
    fmt = f"{BYTE_ORDER}{SAMPLES_PER_FRAME * 2}i"  # 'i' = signed int (int32)
    #values = struct.unpack(fmt, raw_data[1:num_bytes - 1])  # Skip header and CRC
    values = struct.unpack(fmt, raw_data[1:(SAMPLES_PER_FRAME * 4 * 2 + 1)])  # Skip header and CRC

    a = np.zeros((BIN_COUNT, CHIRPS_PER_FRAME), dtype=np.float32)

    # Format is
    # values[0]: Doppler[0], Range[0] (Real)
    # values[1]: Doppler[0], Range[0] (Imag)
    # values[2]: Doppler[0], Range[1] (Real)
    # ...

    # Extract maxvalue to change the limits of the imshow plot
    max_value = 0
    for chirp in range(CHIRPS_PER_FRAME):
        for bin in range(BIN_COUNT):
            real =  q0_to_float(values[chirp * (BIN_COUNT * 2) + bin * 2] / 256, 23)         # on 24 bits only
            imag =  q0_to_float(values[chirp * (BIN_COUNT * 2) + bin * 2 + 1] / 256, 23)     # on 24 bits only
            magnitude = np.sqrt(real**2 + imag**2)  # Magnitude

            if (magnitude > max_value):
                max_value = magnitude

            a[bin, chirp] = magnitude

    # Split in 2
    splitted = np.split(a, 2, axis=1)
    # Reorder to have the first half at the bottom and the second half at the top
    reordered_a = np.concatenate((splitted[1], splitted[0]), axis=1)

    im.set_clim(vmax=max_value)
    im.set_array(reordered_a)

    return im,

# Start animation
ani = animation.FuncAnimation(
    fig, update, frames=50, interval=50, blit=True
)

plt.grid(True)
plt.show()