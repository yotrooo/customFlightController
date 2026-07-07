import matplotlib
matplotlib.use('TkAgg')  # Force a windowed backend

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import math

# --- Configuration ---
WINDOW_SIZE = 200          
STEP_START = 40            
ANIMATION_INTERVAL_MS = 30 
SKIP_SAMPLES = 50          # How many samples to skip with arrow keys

# Filter coefficients
ALPHA_LOW = 0.05   
ALPHA_HIGH = 0.4   

# Noise configuration
NOISE_AMPLITUDE = 0.25
NOISE_FREQ = 10   

# --- State Variables ---
x_history = [0.0] * WINDOW_SIZE
y_low_history = [0.0] * WINDOW_SIZE
y_high_history = [0.0] * WINDOW_SIZE

current_sample_idx = 0
is_paused = False

# --- Setup Plot ---
# Reduced figsize slightly to fit smaller screens perfectly
fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 6), sharex=True)
fig.suptitle("Real-Time LPF: Step Function + Noise\n[SPACE] Pause/Resume  |  [LEFT / RIGHT] Skip Time", fontsize=12)

# 1. Input Graph
ax1.set_ylim(-0.3, 1.3)
ax1.set_title("Input (Step + Sine Noise)")
ax1.set_ylabel("Amplitude")
ax1.grid(True)
# Changed to a solid line to remove the "packet" appearance
line_input, = ax1.plot([], [], color="gray", linestyle="-", alpha=0.8)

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

# --- Math Recalculation (For Skipping Time) ---
def recalc_history():
    """Recalculates the exact state of the filters from t=0 up to current_sample_idx"""
    global x_history, y_low_history, y_high_history
    
    temp_x, temp_y_low, temp_y_high = [], [], []
    y_low, y_high = 0.0, 0.0
    
    # Fast forward the math from 0 to current time
    for i in range(current_sample_idx):
        base_step = 1.0 if i >= STEP_START else 0.0
        x_n = base_step + NOISE_AMPLITUDE * math.sin(NOISE_FREQ * i / (2 * math.pi))
        
        y_low = ALPHA_LOW * x_n + (1 - ALPHA_LOW) * y_low
        y_high = ALPHA_HIGH * x_n + (1 - ALPHA_HIGH) * y_high
        
        temp_x.append(x_n)
        temp_y_low.append(y_low)
        temp_y_high.append(y_high)
        
    # Pad with zeros if we are early in time
    while len(temp_x) < WINDOW_SIZE:
        temp_x.insert(0, 0.0)
        temp_y_low.insert(0, 0.0)
        temp_y_high.insert(0, 0.0)
        
    # Keep only the visible window
    x_history = temp_x[-WINDOW_SIZE:]
    y_low_history = temp_y_low[-WINDOW_SIZE:]
    y_high_history = temp_y_high[-WINDOW_SIZE:]

# --- Keyboard Event Handler ---
def on_key(event):
    global is_paused, current_sample_idx
    
    if event.key == ' ':
        is_paused = not is_paused
    elif event.key == 'right':
        current_sample_idx += SKIP_SAMPLES
        recalc_history()
    elif event.key == 'left':
        current_sample_idx = max(0, current_sample_idx - SKIP_SAMPLES)
        recalc_history()

# Clear default Matplotlib keymaps that might interfere with left/right/space
for key in plt.rcParams:
    if key.startswith('keymap.'):
        for target in ['left', 'right', ' ']:
            if target in plt.rcParams[key]: 
                plt.rcParams[key].remove(target)

# Attach keyboard listener
fig.canvas.mpl_connect('key_press_event', on_key)


# --- Animation Update Loop ---
def update(frame):
    global current_sample_idx, x_history, y_low_history, y_high_history
    
    # Only calculate new samples if we are NOT paused
    if not is_paused:
        # 1. Determine current input
        base_step = 1.0 if current_sample_idx >= STEP_START else 0.0
        x_n = base_step + NOISE_AMPLITUDE * math.sin(NOISE_FREQ * current_sample_idx)
        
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
        
        current_sample_idx += 1
    
    # 4. Generate the current X-axis time array
    x_time_axis = list(range(current_sample_idx - WINDOW_SIZE, current_sample_idx))
    
    # 5. Update plot data (Happens even if paused so skips display immediately)
    line_input.set_data(x_time_axis, x_history)
    line_low.set_data(x_time_axis, y_low_history)
    line_high.set_data(x_time_axis, y_high_history)
    
    # 6. Scroll the X-axis dynamically
    ax1.set_xlim(x_time_axis[0], x_time_axis[-1])
    
    return line_input, line_high, line_low

# --- Execution ---
ani = animation.FuncAnimation(
    fig, 
    update, 
    blit=False, 
    interval=ANIMATION_INTERVAL_MS, 
    cache_frame_data=False
)

plt.show(block=True)