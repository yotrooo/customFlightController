import matplotlib
matplotlib.use('TkAgg')  # Force a windowed backend

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import math

# ==========================================
# 1. DISPLAY CONFIGURATION (EASY TOGGLES)
# ==========================================
DISPLAY_CONFIG = {
    "Input": True,       # The raw step + sine wave
    "Notch": True,       # NEW: Surgical Biquad filter (Removes just the sine wave)
    "High_Alpha": True, # Fast LPF (Passes noise) - Set to False to hide
    "Low_Alpha": True    # Slow LPF (Filters noise but delays signal)
}

# --- Signal Configuration ---
WINDOW_SIZE = 600          
SAMPLES_PER_FRAME = 3      
STEP_START = 150            
ANIMATION_INTERVAL_MS = 20 
SKIP_SAMPLES = 100         

NOISE_AMPLITUDE = 0.1
NOISE_FREQ = 1   

# --- Filter Coefficients ---
ALPHA_LOW = 0.01   
ALPHA_HIGH = 0.4   

# --- Biquad Notch Filter Math ---
# Tuned specifically to target NOISE_FREQ
Q_FACTOR = 5.0 # Higher Q = narrower/sharper notch
_alpha = math.sin(NOISE_FREQ) / (2.0 * Q_FACTOR)

_a0 = 1.0 + _alpha
NOTCH_B0 = 1.0 / _a0
NOTCH_B1 = (-2.0 * math.cos(NOISE_FREQ)) / _a0
NOTCH_B2 = 1.0 / _a0
NOTCH_A1 = (-2.0 * math.cos(NOISE_FREQ)) / _a0
NOTCH_A2 = (1.0 - _alpha) / _a0

# --- State Variables ---
x_history = [0.0] * WINDOW_SIZE
y_low_history = [0.0] * WINDOW_SIZE
y_high_history = [0.0] * WINDOW_SIZE
y_notch_history = [0.0] * WINDOW_SIZE

current_sample_idx = 0
is_paused = False

# ==========================================
# 2. DYNAMIC PLOT SETUP
# ==========================================
# We only create axes for the graphs set to True
active_graphs = []
if DISPLAY_CONFIG["Input"]: active_graphs.append(("Input", "Input (Step + Sine Noise)", "gray"))
if DISPLAY_CONFIG["Notch"]: active_graphs.append(("Notch", f"Notch Filter (Tuned to {NOISE_FREQ} rad/s)", "green"))
if DISPLAY_CONFIG["High_Alpha"]: active_graphs.append(("High_Alpha", f"High Alpha LPF (α={ALPHA_HIGH})", "blue"))
if DISPLAY_CONFIG["Low_Alpha"]: active_graphs.append(("Low_Alpha", f"Low Alpha LPF (α={ALPHA_LOW})", "red"))

num_plots = len(active_graphs)
if num_plots == 0:
    raise ValueError("You must set at least one graph to True in DISPLAY_CONFIG!")

fig, axes = plt.subplots(num_plots, 1, figsize=(10, 2.5 * num_plots), sharex=True)
fig.suptitle("Real-Time Filter Comparison\n[SPACE] Pause/Resume  |  [LEFT / RIGHT] Skip Time", fontsize=12)

# Ensure axes is iterable even if there's only 1 plot
if num_plots == 1: axes = [axes]

lines = {}
for i, (key, title, color) in enumerate(active_graphs):
    ax = axes[i]
    ax.set_ylim(-0.3, 1.3)
    ax.set_title(title)
    ax.set_ylabel("Amplitude")
    ax.grid(True)
    line, = ax.plot([], [], color=color, lw=2 if key != "Input" else 1.5)
    lines[key] = line

axes[-1].set_xlabel("Sample Number (Time)")
plt.tight_layout()

# ==========================================
# 3. MATH & UPDATE LOGIC
# ==========================================
def recalc_history():
    """Recalculates from t=0 so skipping time leaves no artifacts"""
    global x_history, y_low_history, y_high_history, y_notch_history
    
    # Temporary history lists for the recalculation
    hx, hl, hh, hn = [0.0]*2, [0.0]*2, [0.0]*2, [0.0]*2
    
    for i in range(current_sample_idx):
        base_step = 1.0 if i >= STEP_START else 0.0
        x_n = base_step + NOISE_AMPLITUDE * math.sin(NOISE_FREQ * i)
        
        y_low = ALPHA_LOW * x_n + (1 - ALPHA_LOW) * hl[-1]
        y_high = ALPHA_HIGH * x_n + (1 - ALPHA_HIGH) * hh[-1]
        
        # Biquad Notch Difference Equation
        y_notch = (NOTCH_B0 * x_n) + (NOTCH_B1 * hx[-1]) + (NOTCH_B2 * hx[-2]) - (NOTCH_A1 * hn[-1]) - (NOTCH_A2 * hn[-2])
        
        hx.append(x_n)
        hl.append(y_low)
        hh.append(y_high)
        hn.append(y_notch)
        
    # Pad to WINDOW_SIZE and grab the end
    while len(hx) < WINDOW_SIZE + 2:
        hx.insert(0, 0.0); hl.insert(0, 0.0); hh.insert(0, 0.0); hn.insert(0, 0.0)
        
    x_history = hx[-WINDOW_SIZE:]
    y_low_history = hl[-WINDOW_SIZE:]
    y_high_history = hh[-WINDOW_SIZE:]
    y_notch_history = hn[-WINDOW_SIZE:]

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

for key in plt.rcParams:
    if key.startswith('keymap.'):
        for target in ['left', 'right', ' ']:
            if target in plt.rcParams[key]: plt.rcParams[key].remove(target)
fig.canvas.mpl_connect('key_press_event', on_key)

def update(frame):
    global current_sample_idx, x_history, y_low_history, y_high_history, y_notch_history
    
    if not is_paused:
        for _ in range(SAMPLES_PER_FRAME):
            base_step = 1.0 if current_sample_idx >= STEP_START else 0.0
            x_n = base_step + NOISE_AMPLITUDE * math.sin(NOISE_FREQ * current_sample_idx)
            
            y_low_n = ALPHA_LOW * x_n + (1 - ALPHA_LOW) * y_low_history[-1]
            y_high_n = ALPHA_HIGH * x_n + (1 - ALPHA_HIGH) * y_high_history[-1]
            
            # The Notch filter needs current x[n], past x[n-1], x[n-2] and past y[n-1], y[n-2]
            y_notch_n = (NOTCH_B0 * x_n) + \
                        (NOTCH_B1 * x_history[-1]) + \
                        (NOTCH_B2 * x_history[-2]) - \
                        (NOTCH_A1 * y_notch_history[-1]) - \
                        (NOTCH_A2 * y_notch_history[-2])
            
            x_history.pop(0); x_history.append(x_n)
            y_low_history.pop(0); y_low_history.append(y_low_n)
            y_high_history.pop(0); y_high_history.append(y_high_n)
            y_notch_history.pop(0); y_notch_history.append(y_notch_n)
            
            current_sample_idx += 1
            
    x_time_axis = list(range(current_sample_idx - WINDOW_SIZE, current_sample_idx))
    
    # Update only the graphs you turned ON in the config
    if "Input" in lines: lines["Input"].set_data(x_time_axis, x_history)
    if "Notch" in lines: lines["Notch"].set_data(x_time_axis, y_notch_history)
    if "High_Alpha" in lines: lines["High_Alpha"].set_data(x_time_axis, y_high_history)
    if "Low_Alpha" in lines: lines["Low_Alpha"].set_data(x_time_axis, y_low_history)
    
    axes[0].set_xlim(x_time_axis[0], x_time_axis[-1])
    return list(lines.values())

ani = animation.FuncAnimation(fig, update, blit=False, interval=ANIMATION_INTERVAL_MS, cache_frame_data=False)
plt.show(block=True)