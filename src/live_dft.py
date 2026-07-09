import sys
import ctypes
import serial
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import struct
import os

# ==========================================
# 1. Load the C++ SDFT Library
# ==========================================

# 1. Get the folder where live_dft.py lives (customFlightController/src)
script_dir = os.path.dirname(os.path.abspath(__file__))

# 2. Go up one level to the project root (customFlightController)
project_root = os.path.dirname(script_dir)

# 3. Create the absolute path to the DLL
dll_path = os.path.join(project_root, 'sdft_lib.dll')

# 4. Load it safely
print(f"Loading DLL from: {dll_path}")
dft_lib = ctypes.CDLL(dll_path)

# IMPORTANT: Tell Python that update_dft now returns a float!
dft_lib.update_dft.restype = ctypes.c_float
dft_lib.get_magnitudes.restype = ctypes.POINTER(ctypes.c_float)
dft_lib.get_peak_frequency.restype = ctypes.c_float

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
win = pg.GraphicsLayoutWidget(show=True, title="Live Drone Telemetry")
win.resize(1000, 900)

# --- Plot 1: Raw Accelerometer vs Time ---
p_raw = win.addPlot(title="Raw Accelerometer")
p_raw.getAxis('left').enableAutoSIPrefix(enable=False)
p_raw.setLabel('left', 'Acceleration (m/s²)')
p_raw.setLabel('bottom', 'Time (Seconds)')
p_raw.showGrid(x=True, y=True)
curve_raw = p_raw.plot(pen=pg.mkPen('c', width=1.5))

win.nextRow() # Move to the next row in the UI

# --- Plot 2: Notch Filtered Accelerometer vs Time ---
p_filt = win.addPlot(title="Biquad Notch Filtered Accelerometer")
p_filt.getAxis('left').enableAutoSIPrefix(enable=False)
p_filt.setLabel('left', 'Acceleration (m/s²)')
p_filt.setLabel('bottom', 'Time (Seconds)')
p_filt.showGrid(x=True, y=True)
p_filt.setYLink(p_raw)
curve_filt = p_filt.plot(pen=pg.mkPen('m', width=1.5))

win.nextRow() # Move to the bottom row

# --- Plot 3: Frequency Spectrum ---
p_spec = win.addPlot(title="AccX Vibration Spectrum (0-500 Hz)")
p_spec.getAxis('left').enableAutoSIPrefix(enable=False)
p_spec.setLabel('left', 'Magnitude')
p_spec.setLabel('bottom', 'Frequency (Hz)')
p_spec.setYRange(0, 30) 
p_spec.showGrid(x=True, y=True)
curve_spec = p_spec.plot(pen=pg.mkPen('y', width=2))

peak_line = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen('r', width=2, style=QtCore.Qt.PenStyle.DashLine))
p_spec.addItem(peak_line)

peak_label = pg.TextItem(text="Peak: -- Hz", color='r', anchor=(-0.1, 1))
p_spec.addItem(peak_label)

# --- Data Buffers ---
frequencies = np.array([k * (1000.0 / 512.0) for k in range(256)])

TIME_WINDOW = 1000 # Show 1 second of data (1000 samples at 1000Hz)
# Create a time axis from -1.0 seconds to 0.0 seconds
time_axis = np.linspace(-1.0, 0.0, TIME_WINDOW) 

# Rolling buffers to hold the Y-axis data
raw_buffer = np.zeros(TIME_WINDOW)
filt_buffer = np.zeros(TIME_WINDOW)

# ==========================================
# 4. The Real-Time Update Loop
# ==========================================
def update():
    # Temporary lists to batch incoming data 
    new_raw = []
    new_filt = []

    # 1. Read all available binary data in the buffer
    while ser.in_waiting >= 5:
        if ser.read(1)[0] == 165: # 0xA5 Sync Byte
            raw_bytes = ser.read(4)
            if len(raw_bytes) == 4:
                acc_x = struct.unpack('<f', raw_bytes)[0]
                
                # Pass raw float to C++, get the filtered float back
                filtered_x = dft_lib.update_dft(ctypes.c_float(acc_x))
                
                new_raw.append(acc_x)
                new_filt.append(filtered_x)
                
    # 2. If we received new data, roll the buffers and update the Time graphs
    n = len(new_raw)
    if n > 0:
        if n >= TIME_WINDOW:
            raw_buffer[:] = new_raw[-TIME_WINDOW:]
            filt_buffer[:] = new_filt[-TIME_WINDOW:]
        else:
            # Shift old data left, insert new data at the end
            raw_buffer[:-n] = raw_buffer[n:]
            raw_buffer[-n:] = new_raw
            filt_buffer[:-n] = filt_buffer[n:]
            filt_buffer[-n:] = new_filt

        # Draw the time-domain graphs
        curve_raw.setData(time_axis, raw_buffer)
        curve_filt.setData(time_axis, filt_buffer)
        
    # 3. Fetch the updated math from C++ and update the Spectrum graph
    mag_ptr = dft_lib.get_magnitudes()
    peak_hz = dft_lib.get_peak_frequency()
    magnitudes = np.ctypeslib.as_array(mag_ptr, shape=(256,))
    curve_spec.setData(frequencies, magnitudes)
    peak_line.setValue(peak_hz)               
    peak_label.setText(f"Tracking Notch: {peak_hz:.1f} Hz") 
    peak_label.setPos(peak_hz, 25)

# Create a timer to refresh the plot every 16ms (~60 FPS)
timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(16)

# Start the application
if __name__ == '__main__':
    sys.exit(app.exec())