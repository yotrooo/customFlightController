import matplotlib
matplotlib.use('TkAgg')  # FIX 1: Force a windowed backend

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import math

# --- Configuration ---
WINDOW_SIZE = 200          
STEP_START = 40            
ANIMATION_INTERVAL_MS = 30 

# Filter coefficients
ALPHA_LOW = 0.05   
ALPHA_HIGH = 0.4   

# Noise configuration
NOISE_AMPLITUDE = 0.1
NOISE_FREQ = 3   

# --- State Variables ---
x_history = [0.0] * WINDOW_SIZE
y_low_history = [0.0] * WINDOW_SIZE
y_high_history = [0.0] * WINDOW_SIZE

current_sample_idx = 0

# --- Setup Plot ---
fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
fig.suptitle("Real-Time LPF: Step Function + Noise", fontsize=14)

# 1. Input Graph
ax1.set_ylim(-0.3, 1.3)
ax1.set_title("Input (Step + Sine Noise)")
ax1.set_ylabel("Amplitude")
ax1.grid(True)
line_input, = ax1.plot([], [], color="gray", linestyle="--")

# 2. High Alpha Graph
ax2.set_ylim(-0.3, 1.3)
ax2.set_title(f"High Alpha (α={ALPHA_HIGH}) - Fast Response, Passes Noise")
ax2.set_ylabel("Amplitude")
ax2.grid(True)
line_high, = ax2.plot([], [], color="blue", lw=2)

# 3. Low Alpha Graph
ax3.set_ylim(-0.3, 1.3)
ax3.set_title(f"Low Alpha (α={ALPHA_LOW}) - Delayed Response, Filters Noise")
ax3.set_xlabel("Sample Number (Time)")
ax3.set_ylabel("Amplitude")
ax3.grid(True)
line_low, = ax3.plot([], [], color="red", lw=2)

plt.tight_layout()

# --- Animation Update Loop ---
def update(frame):
    global current_sample_idx, x_history, y_low_history, y_high_history
    
    # 1. Determine current input (Step + Sine Noise)
    base_step = 1.0 if current_sample_idx >= STEP_START else 0.0
    noise = NOISE_AMPLITUDE * math.sin(NOISE_FREQ * current_sample_idx)
    x_n = base_step + noise
    
    # 2. Apply the LPF difference equations
    y_low_n = ALPHA_LOW * x_n + (1 - ALPHA_LOW) * y_low_history[-1]
    y_high_n = ALPHA_HIGH * x_n + (1 - ALPHA_HIGH) * y_high_history[-1]
    
    # 3. Slide the history buffers
    x_history.pop(0)
    x_history.append(x_n)
    
    y_low_history.pop(0)
    y_low_history.append(y_low_n)
    
    y_high_history.pop(0)
    y_high_history.append(y_high_n)
    
    # 4. Generate the current X-axis time array
    x_time_axis = list(range(current_sample_idx - WINDOW_SIZE + 1, current_sample_idx + 1))
    
    # 5. Update plot data
    line_input.set_data(x_time_axis, x_history)
    line_low.set_data(x_time_axis, y_low_history)
    line_high.set_data(x_time_axis, y_high_history)
    
    # 6. Scroll the X-axis dynamically
    ax1.set_xlim(x_time_axis[0], x_time_axis[-1])
    
    current_sample_idx += 1
    return line_input, line_high, line_low

# --- Execution ---
# Store animation in a variable to prevent garbage collection
ani = animation.FuncAnimation(
    fig, 
    update, 
    blit=False, 
    interval=ANIMATION_INTERVAL_MS, 
    cache_frame_data=False
)

# FIX 2: Force the script to block and stay open
plt.show(block=True)