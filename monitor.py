"""
Stewart Platform — Real-time monitor with mode control.

STM32 ← Python (4 bytes):
    b'M' + roll_int8 + pitch_int8 + yaw_int8  →  manual mode
    b'B' + 0 + 0 + 0                           →  ball-balance (PID) mode

STM32 → Python (binary, 17 bytes):
    0xAB + sensor_x(f32) + ik_x(f32) + sensor_y(f32) + ik_y(f32)  (little-endian, all degrees)

Usage:
    python monitor.py [PORT]    e.g.  python monitor.py /dev/ttyACM0
"""

import sys
import time
import threading
import collections
import struct
import serial
import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import tkinter as tk
from tkinter import ttk

# ── Configuration ─────────────────────────────────────────────────────────────
PORT        = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
BAUD        = 115200
WINDOW      = 300
Y_RANGE     = 20
ANGLE_LIMIT = 13

# ── Shared data ───────────────────────────────────────────────────────────────
buf_sx   = collections.deque([0.0] * WINDOW, maxlen=WINDOW)
buf_ix   = collections.deque([0.0] * WINDOW, maxlen=WINDOW)
buf_sy   = collections.deque([0.0] * WINDOW, maxlen=WINDOW)
buf_iy   = collections.deque([0.0] * WINDOW, maxlen=WINDOW)
data_lock = threading.Lock()

ser      = None
ser_lock = threading.Lock()

# ── Serial I/O ────────────────────────────────────────────────────────────────
def serial_reader():
    global ser

    while True:
        try:
            ser = serial.Serial(PORT, BAUD, timeout=1)
            root.after(0, lambda: status_var.set(f'Connected: {PORT}'))
            break
        except serial.SerialException as e:
            msg = str(e)
            root.after(0, lambda: status_var.set(f'Waiting for port… ({msg})'))
            time.sleep(1)

    while True:
        try:
            byte = ser.read(1)
            if not byte or byte[0] != 0xAB:
                continue
            payload = ser.read(16)
            if len(payload) < 16:
                continue
            sx, ix, sy, iy = struct.unpack('<ffff', payload)
            with data_lock:
                buf_sx.append(-sx)
                buf_ix.append(ix)
                buf_sy.append(-sy)
                buf_iy.append(iy)
        except struct.error:
            pass


def uart_send(data: bytes):
    with ser_lock:
        if ser and ser.is_open:
            ser.write(data)


def cmd_manual(x_deg: float, y_deg: float):
    roll  = max(-ANGLE_LIMIT, min(ANGLE_LIMIT, int(round(x_deg))))
    pitch = max(-ANGLE_LIMIT, min(ANGLE_LIMIT, int(round(y_deg))))
    uart_send(b'M' + struct.pack('bbb', roll, pitch, 0))


def cmd_balance():
    uart_send(b'B\x00\x00\x00')

# ── Plot ───────────────────────────────────────────────────────────────────────
fig, (ax_x, ax_y) = plt.subplots(1, 2, figsize=(11, 3.5))
fig.patch.set_facecolor('#f0f0f0')
xs = list(range(WINDOW))

for ax, title in ((ax_x, 'X Axis'), (ax_y, 'Y Axis')):
    ax.set_facecolor('#fafafa')
    ax.set_title(title, fontsize=10)
    ax.set_ylabel('Degrees', fontsize=8)
    ax.set_xlabel('Samples', fontsize=8)
    ax.set_xlim(0, WINDOW - 1)
    ax.set_ylim(-Y_RANGE, Y_RANGE)
    ax.axhline(0, color='#bbbbbb', linewidth=0.6)
    ax.grid(True, alpha=0.2)
    ax.tick_params(labelsize=7)

ln_sx, = ax_x.plot(xs, list(buf_sx), color='steelblue', linewidth=1,   label='Sensor')
ln_ix, = ax_x.plot(xs, list(buf_ix), color='tomato',    linewidth=1,   label='IK cmd', linestyle='--')
ln_sy, = ax_y.plot(xs, list(buf_sy), color='steelblue', linewidth=1,   label='Sensor')
ln_iy, = ax_y.plot(xs, list(buf_iy), color='tomato',    linewidth=1,   label='IK cmd', linestyle='--')

ax_x.legend(fontsize=7, loc='upper right')
ax_y.legend(fontsize=7, loc='upper right')
fig.tight_layout(pad=1.5)


def plot_update(_):
    with data_lock:
        sx = list(buf_sx); ix = list(buf_ix)
        sy = list(buf_sy); iy = list(buf_iy)
    ln_sx.set_ydata(sx); ln_ix.set_ydata(ix)
    ln_sy.set_ydata(sy); ln_iy.set_ydata(iy)
    return ln_sx, ln_ix, ln_sy, ln_iy

# ── UI ─────────────────────────────────────────────────────────────────────────
root = tk.Tk()
root.title('Stewart Platform Monitor')
root.resizable(False, False)
root.configure(bg='#f0f0f0')

status_var = tk.StringVar(value='Connecting…')

# Graph
graph_frame = tk.Frame(root, bg='#f0f0f0')
graph_frame.pack(fill='x', padx=8, pady=(8, 0))
canvas = FigureCanvasTkAgg(fig, master=graph_frame)
canvas.get_tk_widget().pack()

# Control panel
ctrl = tk.LabelFrame(root, text='Control', padx=12, pady=10, bg='#f0f0f0')
ctrl.pack(fill='x', padx=8, pady=8)

mode_var = tk.StringVar(value='manual')

radio_row = tk.Frame(ctrl, bg='#f0f0f0')
radio_row.pack(anchor='w')

tk.Radiobutton(radio_row, text='Manual', variable=mode_var, value='manual',
               bg='#f0f0f0', font=('TkDefaultFont', 10),
               command=lambda: switch_panel('manual')).pack(side='left', padx=(0, 24))

tk.Radiobutton(radio_row, text='Referans Takibi', variable=mode_var, value='referans',
               bg='#f0f0f0', font=('TkDefaultFont', 10),
               command=lambda: switch_panel('referans')).pack(side='left')

ttk.Separator(ctrl, orient='horizontal').pack(fill='x', pady=(8, 10))

panel_host = tk.Frame(ctrl, bg='#f0f0f0')
panel_host.pack(fill='x')

# ── Manual panel ──────────────────────────────────────────────────────────────
manual_panel = tk.Frame(panel_host, bg='#f0f0f0')

tk.Label(manual_panel, text='X angle (°):', bg='#f0f0f0').grid(row=0, column=0, sticky='e', padx=(0, 6), pady=3)
x_entry = tk.Entry(manual_panel, width=8)
x_entry.insert(0, '0')
x_entry.grid(row=0, column=1, pady=3)

tk.Label(manual_panel, text='Y angle (°):', bg='#f0f0f0').grid(row=1, column=0, sticky='e', padx=(0, 6), pady=3)
y_entry = tk.Entry(manual_panel, width=8)
y_entry.insert(0, '0')
y_entry.grid(row=1, column=1, pady=3)

tk.Label(manual_panel, text=f'Angle limit: ±{ANGLE_LIMIT}°',
         fg='#888888', bg='#f0f0f0', font=('TkDefaultFont', 9, 'italic')
         ).grid(row=0, column=2, rowspan=2, padx=16)

manual_err = tk.StringVar()
tk.Label(manual_panel, textvariable=manual_err, fg='#cc0000',
         bg='#f0f0f0', font=('TkDefaultFont', 8)).grid(row=2, column=0, columnspan=3, sticky='w', pady=(2, 0))


def on_send():
    try:
        x = float(x_entry.get())
        y = float(y_entry.get())
    except ValueError:
        manual_err.set('Invalid input — enter numeric values.')
        return
    if abs(x) > ANGLE_LIMIT or abs(y) > ANGLE_LIMIT:
        manual_err.set(f'Values must be within ±{ANGLE_LIMIT}°.')
        return
    manual_err.set('')
    cmd_manual(x, y)


tk.Button(manual_panel, text='Send', command=on_send, width=8
          ).grid(row=3, column=0, columnspan=2, sticky='w', pady=(8, 0))

# ── Referans takibi panel ─────────────────────────────────────────────────────
referans_panel = tk.Frame(panel_host, bg='#f0f0f0')

tk.Label(referans_panel,
         text='Lütfen panele dokunun.',
         bg='#f0f0f0', fg='#333333',
         font=('TkDefaultFont', 11)).pack(anchor='w', pady=(0, 10))

tk.Button(referans_panel, text='Start', command=cmd_balance, width=8).pack(anchor='w')


def switch_panel(mode: str):
    if mode == 'manual':
        referans_panel.pack_forget()
        manual_panel.pack(anchor='w')
    else:
        manual_panel.pack_forget()
        referans_panel.pack(anchor='w')


switch_panel('manual')

# Status bar
tk.Label(root, textvariable=status_var, anchor='w',
         fg='#555555', bg='#e0e0e0', font=('TkDefaultFont', 8),
         padx=6, pady=2).pack(fill='x')

# ── Run ───────────────────────────────────────────────────────────────────────
threading.Thread(target=serial_reader, daemon=True).start()
ani = animation.FuncAnimation(fig, plot_update, interval=50, blit=True, cache_frame_data=False)
root.mainloop()
