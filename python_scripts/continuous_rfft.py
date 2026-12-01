import serial
import struct
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import time
import numpy as np

COM_PORT = "COM26"
BAUD_RATE = 2000000

DISPLAY_LOG = True
DISPLAY_METERS = True

ANTENNA_COUNT = 3
SAMPLES_PER_CHIRP = 256
BIN_COUNT = 256 // 2
ULP_RANGE_RESOLUTION_M = 0.07817353628520499

OVERHEAD_BYTES = 2  # 1 byte header + 1 byte CRC
BYTES_PER_SAMPLE = 8  # 8 bytes per sample (complex int32)

NUM_BYTES = OVERHEAD_BYTES + ANTENNA_COUNT * BIN_COUNT * BYTES_PER_SAMPLE
BYTE_ORDER = "<"          # "<" = little-endian, ">" = big-endian (must match your device)

def q0_to_float(x: int, e: int = 23) -> float:
    return float(x) / (1 << e)

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=2)

fig, ax = plt.subplots(figsize=(10, 5))
lines = []
for antenna_index in range(ANTENNA_COUNT):
    line, = ax.plot([], [], marker="o", markersize=3, linewidth=1, label=f"Antenna {antenna_index + 1}")
    lines.append(line)

ax.set_title("Data coming from BGT60CUTR13AIP")
ax.set_xlabel("Bin index")

if DISPLAY_LOG:
    ax.set_ylabel("Magnitude (dbFS)")
    ax.set_ylim(-100, 0)
else:
    ax.set_ylabel("Magnitude")
    ax.set_ylim(0, 1)

if DISPLAY_METERS:
    ax.set_xlabel("Bin (meters)")
    ax.set_xlim(0, BIN_COUNT * ULP_RANGE_RESOLUTION_M)
else:
    ax.set_xlabel("Bin index")
    ax.set_xlim(0, BIN_COUNT)
    
ax.grid(True)

# Stop
command = b'\x63'
ser.write(command)

# Wait a little bit
time.sleep(0.5)

# Read all
ser.read_all()

# Start
# command = b'\x42'
# ser.write(command)

print("Let's go")

restart_required_in = -1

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
            return lines

    # In case not enough, directly return
    if (ser.in_waiting < num_bytes):
        return lines

    raw_data = ser.read(num_bytes)

    if len(raw_data) != num_bytes:
        return lines

    if (raw_data[0] != 0x55):
        print(f"Invalid header: {raw_data[0]}")
        # Stop
        command = b'\x63'
        ser.write(command)
        restart_required_in = -10
        return lines

    # Unpack raw bytes into a tuple of signed 32-bit integers
    fmt = f"{BYTE_ORDER}{ANTENNA_COUNT * SAMPLES_PER_CHIRP}i"  # 'i' = signed int (int32)
    values = struct.unpack(fmt, raw_data[1:num_bytes - 1])  # Skip header and CRC

    # Divide all values by 256 (shift by 8 bits)
    values = [v // 256 for v in values]
    if DISPLAY_LOG:
        values = [q0_to_float(v,23) for v in values]
    else:
        # No unit - just make the signal big for visualization
        values = [q0_to_float(v,17) for v in values]

    # Convert complex numbers to magnitudes
    values = [((values[i]**2 + values[i + 1]**2)**0.5) for i in range(0, len(values), 2)]
    for antenna in range(ANTENNA_COUNT):
        start_index = antenna * (SAMPLES_PER_CHIRP // 2)
        end_index = start_index + (SAMPLES_PER_CHIRP // 2)
        antenna_value = values[start_index:end_index]
        if DISPLAY_LOG:
            antenna_value = 20 * np.log10(antenna_value)

        if DISPLAY_METERS:
            x_axis = np.arange(0, BIN_COUNT) * ULP_RANGE_RESOLUTION_M
            lines[antenna].set_data(x_axis, antenna_value)
        else:
            lines[antenna].set_data(range(len(antenna_value)), antenna_value)
        
    return lines

ani = animation.FuncAnimation(fig, update, interval=50, blit=True, cache_frame_data=False)
plt.tight_layout()
plt.show()

ser.close()