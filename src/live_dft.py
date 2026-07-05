import sys
import ctypes
import serial
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import struct

# ==========================================
# 1. Load the C++ SDFT Library
# ==========================================
dft_lib = ctypes.CDLL('./sdft_lib.dll')
dft_lib.get_magnitudes.restype = ctypes.POINTER(ctypes.c_float)

# ==========================================
# 2. Connect to Bluetooth
# ==========================================
PORT = "COM9" # Change to your outgoing Bluetooth COM port
BAUD = 115200

print(f"Connecting to {PORT}...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=2)
    print("Connected! Listening for telemetry...")
except Exception as e:
    print(f"Failed to connect: {e}")
    sys.exit(1)

# ==========================================
# 3. Setup the Live Plot (PyQtGraph)
# ==========================================
app = QtWidgets.QApplication(sys.argv)
win = pg.GraphicsLayoutWidget(show=True, title="Live Drone Spectrum")
win.resize(1000, 600)

plot = win.addPlot(title="AccX Vibration Spectrum (0-500 Hz)")
plot.getAxis('left').enableAutoSIPrefix(enable=False)
plot.setLabel('left', 'Magnitude')
plot.setLabel('bottom', 'Frequency (Hz)')
plot.setYRange(0, 15) # Adjust this Y-axis limit based on your actual data heights
plot.showGrid(x=True, y=True)

curve = plot.plot(pen=pg.mkPen('y', width=2))

# Pre-calculate the frequency labels for bins 0 to 255
# current_freq = k * (1000.0 / 512.0)
frequencies = np.array([k * (1000.0 / 512.0) for k in range(256)])

# ==========================================
# 4. The Real-Time Update Loop
# ==========================================
# ==========================================
# 4. The Real-Time Update Loop
# ==========================================
def update():
    # 1. Read binary data (We need at least 5 bytes: 1 Sync + 4 Float)
    while ser.in_waiting >= 5:
        # Check if the current byte is our Sync Byte (0xA5 is 165 in decimal)
        if ser.read(1)[0] == 165:
            # We found the start! Read the next 4 bytes
            raw_bytes = ser.read(4)
            
            if len(raw_bytes) == 4:
                # Decode the raw bytes back into a float
                # '<f' tells Python to expect a Little-Endian Float (which the Teensy uses)
                acc_x = struct.unpack('<f', raw_bytes)[0]
                
                # Pass the float into our C++ library
                dft_lib.update_dft(ctypes.c_float(acc_x))
                
    # 2. Fetch the updated math from C++
    mag_ptr = dft_lib.get_magnitudes()
    
    # 3. Convert C-pointer to a fast NumPy array and update the screen
    magnitudes = np.ctypeslib.as_array(mag_ptr, shape=(256,))
    curve.setData(frequencies, magnitudes)

# Create a timer to refresh the plot every 16ms (~60 FPS)
timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(16)

# Start the application
if __name__ == '__main__':
    sys.exit(app.exec())


