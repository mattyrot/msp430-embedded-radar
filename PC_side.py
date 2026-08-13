# *******************************************
# MSP430 Multi-Modal Embedded Radar & Optical Tracking System
# Submitted by: Matty Rotman and Hagai Josef

# *******************************************

import FreeSimpleGUI as sg
import time
import serial as ser
import math
import numpy as np
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# ------------------------------ Constants ---------------------------------- #
PORT_NAME            = 'COM7'
BAUD_RATE            = 9600
SERIAL_READ_TERM     = b'\n'

FILE_TYPE_SCRIPT     = 'S'
FILE_TYPE_TEXT       = 'T'
FILE_NAME_MAX_LEN    = 11  # FS_FILE_NAME_MAX_LEN - 1 on MCU
FS_STORAGE_SEG_BYTES = 0x0200
FS_STORAGE_SEG_COUNT = 4
FS_STORAGE_SIZE      = FS_STORAGE_SEG_BYTES * FS_STORAGE_SEG_COUNT  # mirrors MCU flash disk size (2048 bytes)
FILE_HEADER_BYTES    = 6   # sizeof(FileHeader) on MCU
FILE_MAX_PAYLOAD     = FS_STORAGE_SIZE - (FILE_HEADER_BYTES + FILE_NAME_MAX_LEN)
FILE_OP_TIMEOUT      = 4.0  # seconds for handshake steps

# --- Object extraction tuning (HC-SR04) ---
OBJ_DISTANCE_JUMP_CM = 6
OBJ_MIN_POINTS       = 3
OBJ_MAX_RANGE_CM     = 400
OBJ_BAND_ABS_CM      = 8
OBJ_BAND_REL_FRAC    = 0.08    # tighter band to avoid eating background

SMOOTH_WINDOW        = 3        # median filter window (must be odd)

LIGHT_LDR1_MAX_COUNTS       = 1023
LIGHT_REQUIRED_CONSECUTIVE  = 2  # require run length >=2 (via 'held' logic)

# ------------------------------ Serial Link -------------------------------- #
class Link:
    def __init__(self, port, baud):
        self.s = ser.Serial(
            port,
            baudrate=baud,
            bytesize=ser.EIGHTBITS,
            parity=ser.PARITY_NONE,
            stopbits=ser.STOPBITS_ONE,
            timeout=1
        )
        self.s.reset_input_buffer()
        self.s.reset_output_buffer()
        self.lock = threading.Lock()  # Thread-safe UART access

    def cmd(self, c):  # write a single ASCII char command
        with self.lock:
            self.s.write(bytes(c, 'ascii'))
            time.sleep(0.05)

    def write_bytes(self, data: bytes, *, delay: float = 0.0):
        if not data:
            return
        with self.lock:
            self.s.write(data)
            self.s.flush()
        if delay > 0:
            time.sleep(delay)

    def read_byte(self, *, timeout: Optional[float] = None) -> Optional[bytes]:
        with self.lock:
            original_timeout = self.s.timeout
            if timeout is not None:
                self.s.timeout = timeout
            try:
                data = self.s.read(1)
            finally:
                if timeout is not None:
                    self.s.timeout = original_timeout
            return data if data else None

    def read_exact(self, length: int, *, timeout: Optional[float] = None) -> Optional[bytes]:
        if length <= 0:
            return b''
        deadline = None
        if timeout is not None:
            deadline = time.time() + timeout
        buffer = bytearray()
        while len(buffer) < length:
            remaining = None
            if deadline is not None:
                remaining = deadline - time.time()
                if remaining <= 0:
                    break
            chunk = self.read_byte(timeout=remaining)
            if chunk is None:
                break
            buffer.extend(chunk)
        return bytes(buffer) if len(buffer) == length else None

    def read_until_byte(self, target: bytes, *, timeout: Optional[float] = None) -> Optional[bytes]:
        deadline = None
        if timeout is not None:
            deadline = time.time() + timeout
        while True:
            remaining = None
            if deadline is not None:
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
            chunk = self.read_byte(timeout=remaining)
            if chunk is None:
                return None
            if chunk == target:
                return chunk

    def read_line_ascii(self):
        with self.lock:
            data = b''
            while data[-1:] != SERIAL_READ_TERM:
                data += self.s.read(1)
            return data.decode('ascii')

    def reset_buffers(self, *, flush_output: bool = False):
        with self.lock:
            self.s.reset_input_buffer()
            if flush_output:
                self.s.reset_output_buffer()

# Global link
uart = None

# ----------------------------- Small Helpers ------------------------------- #
def ui_print(win, key, text, *, append=True):
    win[key].update(text, append=append)

def ui_print_color(win, key, text, tag, color):
    w = win[key].Widget
    w.tag_configure(tag, foreground=color)
    w.insert("end", text, tag)

def pad_int(n, width=3):
    return str(n).rjust(width, '0')

def send_angle_value(angle):
    payload = pad_int(angle)
    with uart.lock:
        uart.s.write(payload.encode("ascii"))
        uart.s.flush()


def _read_numeric_line(cast):
    while True:
        raw = uart.read_line_ascii()
        if raw is None:
            return None
        stripped = raw.strip()
        if not stripped:
            continue
        stripped = stripped.lstrip('W').strip()
        if not stripped:
            continue
        try:
            return cast(stripped)
        except ValueError:
            continue


def read_int_line():
    return _read_numeric_line(int)


def read_float_line():
    value = _read_numeric_line(float)
    return value


def collect_light_calibration(log_fn, progress_fn=None):
    uart.reset_buffers(flush_output=True)
    if progress_fn:
        progress_fn(0)
    log_fn("Starting LDR calibration; press PB0 for each sample...\n")
    uart.cmd('J')
    cal = []
    sample = 0
    while sample < 10:
        log_fn(f"Awaiting sample {sample + 1}...\n")
        l1 = read_int_line()
        l2 = read_int_line()
        if l1 is None or l2 is None:
            continue
        cal.append(l1)
        log_fn(f"Sample {sample + 1}: LDR1 ADC {l1}\n")
        sample += 1
        if progress_fn:
            progress_fn(sample)
        time.sleep(0.05)

    expanded = expand_calibration_array(cal, 50)
    write_calibration(expanded)
    log_fn("Calibration complete. Saved to calibration_values.txt\n")
    return cal

def degree_array_len(n, start_deg=5.0, end_deg=180.0):
    if n <= 1:
        return [start_deg]
    step = (end_deg - start_deg) / (n - 1)   # fixed so last = 180
    return [round(start_deg + i * step, 1) for i in range(n)]

def degree_array_between(n, start_deg, end_deg):
    if n <= 1:
        return [float(start_deg)]
    start_deg = float(start_deg)
    end_deg   = float(end_deg)
    step = (end_deg - start_deg) / (n - 1)
    return [round(start_deg + i * step, 3) for i in range(n)]

def expand_calibration_array(samples, new_len):
    out = np.zeros(new_len)
    for i in range(new_len):
        idx = i // 5
        frac = i % 5
        if i < 45:
            v = samples[idx] + (samples[idx + 1] - samples[idx]) * (frac / 5.0)
        else:
            v = samples[9]
        out[i] = v
    return out.tolist()

def hcsr04_half_angle(rho_cm: float) -> float:
    if rho_cm <= 20:  return 5.5
    if rho_cm <= 40:  return 6.5
    if rho_cm <= 80:  return 7.5
    if rho_cm <= 150: return 8.5
    return 9.0

def write_calibration(values):
    with open('calibration_values.txt', 'w') as f:
        for v in values:
            f.write(f"{v}\n")

def measure_two_ldr_samples():
    l1_raw = read_int_line()
    time.sleep(0.25)
    if l1_raw is None or l1_raw > 1023:
        return [-1, 0]  # signal end (idx+1 == 0) and no reading
    _l2_raw = read_int_line()  # consume, ignore
    idx = find_fitting_index_l1(l1_raw)
    return [idx, l1_raw]

def find_fitting_index_l1(ldr1_counts):
    with open('calibration_values.txt', 'r') as f:
        cal = [float(line.strip()) for line in f]  # volts
    l1_volts = float(ldr1_counts)     # convert ONLY here to match cal
    # nearest neighbor over 50 entries
    diffs = [abs(v - l1_volts) for v in cal]
    best_i = int(np.argmin(diffs))
    return best_i
    # return 49 - best_i  # keep your original distance mapping

# ------------------------------ Plot Helpers ------------------------------- #
# >>> NEW: collapse contiguous runs of nonzero lights to their midpoint only
def midpoints_only(light_hits):
    n = len(light_hits)
    mids = [0] * n
    i = 0
    while i < n:
        if light_hits[i] > 0:
            s = i
            while i + 1 < n and light_hits[i + 1] > 0:
                i += 1
            e = i
            m = (s + e) // 2
            mids[m] = light_hits[m]  # keep the distance of the midpoint sample
        i += 1
    return mids

def plot_scan_points_with_lights(distances, lights, angles, title):
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Canvas(key="-CANVAS-", size=(1200, 720), expand_x=True, expand_y=True)]
    ]
    win = sg.Window(title, layout, finalize=True, resizable=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    fig, ax = plt.subplots(figsize=(12, 7.2)) # Control aspect ratio
    fig.set_facecolor('#FFFFFF')

    # Draw semicircle
    dmax = max(distances + lights, default=50)
    dmax = dmax if dmax > 0 else 50
    theta = np.linspace(0, np.pi, 180)
    ax.plot(dmax * np.cos(theta), dmax * np.sin(theta), color='gray', linewidth=1)

    # Plot points
    lights_mid = midpoints_only(lights)
    for d, l, a in zip(distances, lights_mid, angles):
        rad = math.radians(a)
        if l > 0:
            lx, ly = l * math.cos(rad), l * math.sin(rad)
            ax.scatter([lx], [ly], color='yellow', s=80, edgecolors='black')
            ax.text(lx, ly + (dmax * 0.05), f"({l}cm, {a}deg)", ha='center', va='bottom', fontsize=10)
        if d > 0:
            ox, oy = d * math.cos(rad), d * math.sin(rad)
            ax.scatter([ox], [oy], color='gray', s=20)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-(dmax + 5), dmax + 5)
    ax.set_ylim(-5, dmax + 10)
    ax.axis("off")

    ax.text(dmax, -2, "0 deg", ha="center", va="top", fontsize=12)
    ax.text(-dmax, -2, "180 deg", ha="center", va="top", fontsize=12)

    canvas = FigureCanvasTkAgg(fig, master=win["-CANVAS-"].TKCanvas)
    canvas.draw()
    canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

    while True:
        ev, _ = win.read()
        if ev in (sg.WINDOW_CLOSED, "-ESCAPE-"):
            break
    win.close()

def median_smooth(a, k=3):
    if k < 2 or k % 2 == 0:  # force odd >=3
        k = 3
    n = len(a)
    if n == 0:
        return []
    r = k // 2
    out = []
    for i in range(n):
        lo = max(0, i - r)
        hi = min(n, i + r + 1)
        window = [x for x in a[lo:hi] if x > 0]
        out.append(int(np.median(window)) if window else 0)
    return out

# ---------------------- NEW: object extraction + plot ----------------------- #
def extract_objects(distances, angles,
                    join_jump=OBJ_DISTANCE_JUMP_CM,
                    min_points=OBJ_MIN_POINTS,
                    max_range=OBJ_MAX_RANGE_CM):
    n = len(distances)
    if n == 0:
        return []

    dists = median_smooth(distances, SMOOTH_WINDOW)

    objects = []
    i = 0
    while i < n:
        while i < n and (dists[i] <= 0 or dists[i] > max_range):
            i += 1
        if i >= n:
            break

        # raw cluster by proximity
        start = i
        lastd = dists[i]
        i += 1
        while i < n and dists[i] > 0 and dists[i] <= max_range and abs(dists[i] - lastd) <= join_jump:
            lastd = dists[i]
            i += 1
        end = i - 1
        if end - start + 1 < min_points:
            continue

        idxs = list(range(start, end + 1))
        cl_d = [dists[k] for k in idxs]
        cl_a = [angles[k] for k in idxs]

        rho = float(np.median(cl_d))
        phi = float(np.median(cl_a))
        band = max(OBJ_BAND_ABS_CM, OBJ_BAND_REL_FRAC * rho)

        # longest contiguous in-band run around rho
        best_len = 0
        best_s = best_e = None
        cur_s = None
        cur_len = 0
        for k in idxs:
            if abs(dists[k] - rho) <= band:
                if cur_s is None:
                    cur_s = k
                    cur_len = 1
                else:
                    cur_len += 1
                if cur_len > best_len:
                    best_len = cur_len
                    best_s = cur_s
                    best_e = k
            else:
                cur_s = None
                cur_len = 0
        if best_len < min_points:
            continue

        span_deg_meas = abs(angles[best_e] - angles[best_s])

        half = hcsr04_half_angle(rho)
        span_deg_eff = max(0.0, span_deg_meas - 2.0 * half)

        width = 2.0 * rho * math.sin(math.radians(span_deg_eff) / 2.0)

        a_min = min(angles[best_s], angles[best_e])
        a_max = max(angles[best_s], angles[best_e])

        objects.append({
            "rho": rho, "phi": phi, "width": width,
            "a_min": a_min, "a_max": a_max, "count": best_len
        })

    return objects

def plot_objects_semicircle(objs, title="Objects (ρ - Distance, \u03C6 Angle, l - Width)"):
    """Bigger semicircle with the title inside the arc."""
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Canvas(key="-CANVAS-", size=(1200, 720))]
    ]
    win = sg.Window(title, layout, finalize=True, resizable=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    fig, ax = plt.subplots(figsize=(12, 7.2))

    theta = np.linspace(0, np.pi, 361)  # 0..180°
    R = 1.0
    x = R * np.cos(theta)
    y = R * np.sin(theta)
    ax.plot(x, y, linewidth=1.5)

    for o in objs:
        th = math.radians(o["phi"])
        px, py = R * math.cos(th), R * math.sin(th)
        ax.scatter([px], [py], s=120)
        ax.text(px, py + 0.08,
                f"({int(round(o['rho']))}cm, {int(round(o['phi']))}deg, {int(round(o['width']))}cm)",
                ha="center", va="bottom", fontsize=12)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-1.12, 1.12)
    ax.set_ylim(-0.05, 1.10)
    ax.axis("off")

    ax.text(R, 0, "0 deg",   ha="left",  va="top", fontsize=12)
    ax.text(-R, 0, "180 deg", ha="right", va="top", fontsize=12)

    # title inside the semicircle (bottom center)
    ax.text(0, R*0.15, title,
            ha="center", va="center", fontsize=18, fontweight="bold")

    canvas = FigureCanvasTkAgg(fig, master=win["-CANVAS-"].TKCanvas)
    canvas.draw()
    canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

    while True:
        ev, _ = win.read()
        if ev in (sg.WINDOW_CLOSED, "-ESCAPE-"):
            break
    win.close()

# NEW: plot both objects and light sources on the same semicircle
def plot_objects_and_lights_semicircle(objs, lights, angles, title):
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Canvas(key="-CANVAS-", size=(1200, 720), expand_x=True, expand_y=True)]
    ]
    win = sg.Window(title, layout, finalize=True, resizable=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    fig, ax = plt.subplots(figsize=(12, 7.2))
    fig.set_facecolor('#FFFFFF')

    # Determine max radius from both objects and lights
    obj_max_rho = max([o['rho'] for o in objs]) if objs else 0
    light_max_dist = max(lights) if any(l > 0 for l in lights) else 0
    dmax = max(obj_max_rho, light_max_dist, 50) # Use a default of 50 if no data

    # Draw semicircle scaled to dmax
    theta = np.linspace(0, np.pi, 180)
    ax.plot(dmax * np.cos(theta), dmax * np.sin(theta), color='gray', linewidth=1)

    # Plot extracted objects
    for o in objs:
        rad = math.radians(o["phi"])
        # Plot objects at their actual rho and phi
        ox, oy = o['rho'] * math.cos(rad), o['rho'] * math.sin(rad)
        ax.scatter([ox], [oy], color='blue', s=120, edgecolors='black', zorder=5)
        ax.text(ox, oy + (dmax * 0.05),
                f"({int(round(o['rho']))}cm, {int(round(o['phi']))}deg, {int(round(o['width']))}cm)",
                ha="center", va="bottom", fontsize=10, color='blue')

    # Plot light sources (midpoints only)
    lights_mid = midpoints_only(lights)
    for l, a in zip(lights_mid, angles):
        if l > 0:
            rad = math.radians(a)
            lx, ly = l * math.cos(rad), l * math.sin(rad)
            ax.scatter([lx], [ly], color='yellow', s=80, edgecolors='black', zorder=4)
            ax.text(lx, ly + (dmax * 0.05), f"({l}cm, {a}deg)", ha='center', va='bottom', fontsize=10)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-(dmax + 5), dmax + 5)
    ax.set_ylim(-5, dmax + 10)
    ax.axis("off")

    ax.text(dmax, -2, "0 deg", ha="center", va="top", fontsize=12)
    ax.text(-dmax, -2, "180 deg", ha="center", va="top", fontsize=12)

    canvas = FigureCanvasTkAgg(fig, master=win["-CANVAS-"].TKCanvas)
    canvas.draw()
    canvas.get_tk_widget().pack(side="top", fill="both", expand=True)

    while True:
        ev, _ = win.read()
        if ev in (sg.WINDOW_CLOSED, "-ESCAPE-"):
            break
    win.close()

# ------------------------------- UI Screens -------------------------------- #
def ui_objects_scan():
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Enter Masking Distance CM (<=400):"), sg.InputText(key="-DISTANCE-")],
        [sg.Button("Start Objects Scan", key="-SCAN-"), sg.Button("Back", key="-BACK-")],
    [sg.Output(key="-OUTPUT-", size=(60, 25), text_color="black", background_color="#FFFFFF",
           expand_x=True, expand_y=True)]
    ]
    win = sg.Window("Objects Detector System", layout, resizable=True,
                    return_keyboard_events=True, finalize=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    while True:
        ev, vals = win.read()
        if ev in (sg.WINDOW_CLOSED, "-BACK-", "-ESCAPE-"):
            uart.cmd('0')
            break

        elif ev == "-SCAN-" or ev == '\r':

            try:
                mask_d = max(0, min(int(vals["-DISTANCE-"]), OBJ_MAX_RANGE_CM))
            except Exception:
                mask_d = OBJ_MAX_RANGE_CM

            # start scan
            uart.cmd('S')
            a_start = read_float_line()  # angle1 from MCU
            a_end   = read_float_line()  # angle2 from MCU

            raw = []
            while True:
                win.refresh()
                d = read_int_line()
                if d is None:
                    continue
                if d == 999:
                    break
                raw.append(d)
                sample_label = f"Sample {len(raw):03d}: {d} cm"
                ui_print(win, "-OUTPUT-", sample_label, append=True)
                if d > mask_d:
                    ui_print_color(win, "-OUTPUT-", " (MASKED)\n", "red_text", "red")
                else:
                    ui_print_color(win, "-OUTPUT-", " (OK)\n", "green_text", "green")

            distances = [d if d <= mask_d else 0 for d in raw]

            N_STABILIZE = 5
            for k in range(min(N_STABILIZE, len(distances))):
                distances[k] = 0

            degrees = degree_array_between(len(distances), a_start, a_end)

            ui_print(win, "-OUTPUT-", f"\nMCU angles: {a_start}→{a_end} | samples: {len(distances)} "
                                      f"| step≈{abs(degrees[1]-degrees[0]) if len(degrees)>1 else 0:.3f}°\n", append=True)

            ui_print(win, "-OUTPUT-", f"\nDistance array: {distances}\n", append=True)
            ui_print(win, "-OUTPUT-", f"Degree array:   {degrees}\n", append=True)

            objs = extract_objects(distances, degrees)
            ui_print(win, "-OUTPUT-", f"\nDetected {len(objs)} object(s):\n", append=True)
            for k, o in enumerate(objs, 1):
                ui_print(
                    win, "-OUTPUT-",
                    f"{k}) ρ={o['rho']:.0f} cm, φ={o['phi']:.0f}°, l={o['width']:.0f} cm"
                    f"  [span {o['a_min']:.1f}–{o['a_max']:.1f}°, {o['count']} samples]\n",
                    append=True
                )

            plot_objects_semicircle(objs, "Objects (ρ - Distance, \u03C6 Angle, l - Width)")

            win["-SCAN-"].update(disabled=False)
            win["-BACK-"].update(disabled=False)

    win.close()

def ui_telemeter():
    dyn = 0
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Angle [0-180]:", text_color="black", background_color="#FFFFFF"), sg.InputText(key="-ANGLE-")],
        [sg.Button("Start Measure", key="-START-"),
         sg.Button("Stop Measure", key="-STOP-"),
         sg.Button("Back", key="-BACK-")],
        [sg.Output(key="-OUTPUT-", size=(30, 25), text_color="black", background_color="#FFFFFF", expand_x=True, expand_y=True)]
    ]
    win = sg.Window("Telemeter", layout, resizable=True, return_keyboard_events=True,
                    finalize=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    while True:
        win.refresh()
        ev, vals = win.read(timeout=100)
        if ev in (sg.WINDOW_CLOSED, "-BACK-", "-ESCAPE-"):
            uart.cmd('0')
            break

        elif ev == '\r':
            if dyn: # If measuring, Enter should stop it
                win.write_event_value("-STOP-", None)
            else: # If not measuring, Enter should start it
                win.write_event_value("-START-", None)

        elif ev == "-START-":
            win["-START-"].update(disabled=True)
            win["-BACK-"].update(disabled=True)
            win["-STOP-"].update(disabled=False)
            print("Initiation Telemeter")
            win.refresh()

            uart.cmd('T')
            ang = int(vals["-ANGLE-"])
            dyn = 1
            send_angle_value(ang)

        elif ev == "-STOP-":
            win["-STOP-"].update(disabled=True)
            win["-START-"].update(disabled=False)
            win["-BACK-"].update(disabled=False)
            win.refresh()
            uart.cmd('M')
            dyn = 0

        elif ev == "__TIMEOUT__":
            if dyn:
                dist = read_int_line()
                ang  = read_int_line()
                if dist is None or ang is None:
                    continue
                ui_print(win, "-OUTPUT-", f"Distance: {'{:>3}'.format(dist)} CM ", append=True)
                ui_print(win, "-OUTPUT-", f" ,  Angle: {'{:>3}'.format(ang)} deg\n", append=True)

    win.close()

def ui_light_scan():
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Button("Start Light Scan", key="-SCAN-"),
         sg.Button("Calibrate Using PB0", key="-CALIBRATE-"),
         sg.Button("Back", key="-BACK-")],
        [sg.ProgressBar(10, orientation='h', expand_x=True, size=(20, 20),
                        bar_color=("#FCFCFC", '#000000'), key='-PBAR-')],
        [sg.Text(' ', key='-OUT-', enable_events=True, justification='center', expand_x=True,
                 text_color="black", background_color="#FFFFFF")],
        [sg.Output(key="-OUTPUT-", size=(50, 25), text_color="black", background_color="#FFFFFF",
                   expand_x=True, expand_y=True)]
    ]
    win = sg.Window("Light Sources Detector", layout, resizable=True, return_keyboard_events=True,
                    finalize=True, background_color="#FFFFFF")
    win.bind("<Escape>", "-ESCAPE-")

    while True:
        ev, _ = win.read()
        if ev in (sg.WINDOW_CLOSED, "-BACK-", "-ESCAPE-"):
            uart.cmd('0')
            break

        elif ev == "-CALIBRATE-":
            cal = []
            win["-BACK-"].update(disabled=True)
            win["-SCAN-"].update(disabled=True)
            win["-CALIBRATE-"].update(disabled=True)
            win["-CALIBRATE-"].update("Press PB0 to calibrate")
            win['-PBAR-'].update(current_count=0)
            win['-OUT-'].update("")

            def log_fn(msg):
                win.refresh()
                ui_print(win, "-OUTPUT-", msg, append=True)

            def progress_fn(count):
                win['-PBAR-'].update(current_count=count)
                if count == 0:
                    win['-OUT-'].update("")
                else:
                    win['-OUT-'].update(f"sample {count} received")

            cal = collect_light_calibration(log_fn, progress_fn)

            win["-BACK-"].update(disabled=False)
            win["-SCAN-"].update(disabled=False)
            win["-CALIBRATE-"].update("Done Calibrating!")
            win['-PBAR-'].update(current_count=0)

            expanded = expand_calibration_array(cal, 50)
            write_calibration(expanded)

        elif ev == "-SCAN-" or ev == '\r':

            light_distances = []
            mask_dist = 49

            uart.cmd('K')
            _ = read_int_line()  # angle1
            _ = read_int_line()  # angle2

            cnt = 0
            held = 0
            while True:
                win.refresh()
                idx, l1_raw = measure_two_ldr_samples()
                if cnt > 8:
                    light_distance = idx + 1  # 0 means end-of-stream
                    if light_distance == 0:
                        break
                    l1_raw = l1_raw
                    ui_print(win, "-OUTPUT-", f"LDR1 ADC: {l1_raw}", append=True)
                    ui_print(win, "-OUTPUT-", f"  ,  Estimate Distance: {light_distance} CM", append=True)

                    if l1_raw < LIGHT_LDR1_MAX_COUNTS:
                        if light_distance > int(mask_dist):
                            ui_print_color(win, "-OUTPUT-", " <- Too far, Ignored \n", "red_text", "red")
                            light_distances.append(0)
                            held = 0
                        else:
                            ui_print_color(win, "-OUTPUT-", " <- DETECT! \n", "green_text", "green")
                            light_distances.append(light_distance if held >= 1 else 0)
                            held = min(held + 1, LIGHT_REQUIRED_CONSECUTIVE)
                    else:
                        held = 0
                        ui_print_color(win, "-OUTPUT-", " (NOISE) \n", "red_text", "red")
                        light_distances.append(0)
                cnt += 1

            degrees = degree_array_len(len(light_distances))
            ui_print(win, "-OUTPUT-", f"Light distances (raw hits): {light_distances}\n", append=True)
            ui_print(win, "-OUTPUT-", f"Degree array: {degrees}\n", append=True)

            zeros = [0] * len(light_distances)
            plot_scan_points_with_lights(zeros, light_distances, degrees, "Scanner Map (Lights as midpoints)")

            win["-BACK-"].update(disabled=False)
            win["-SCAN-"].update(disabled=False)
            win["-CALIBRATE-"].update(disabled=False)

    win.close()

def ui_light_object_scan():
    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Masking Distance CM:", text_color="black", background_color="#FFFFFF"), sg.InputText(key="-DISTANCE-", size=(20, 1))],
        [sg.Text("Masking range for lights is 0.5 meter", text_color="black", background_color="#FFFFFF")],
        [sg.Button("Start Lights & Object Scan", key="-LIGHT-OBJECT_DETECT-"),
         sg.Button("Back", key="-BACK-")],
        [sg.Output(key="-OUTPUT-", size=(105, 28), expand_x=True, expand_y=True, text_color="black", background_color="#FFFFFF", font=("Consolas", 10))]
    ]
    win = sg.Window("Light Sources and Objects Detector System", layout,
                    background_color='#FFFFFF', resizable=True, return_keyboard_events=True, finalize=True, size=(825, 750))
    win.bind("<Escape>", "-ESCAPE-")

    while True:
        ev, vals = win.read()
        if ev in (sg.WINDOW_CLOSED, "-BACK-", "-ESCAPE-"):
            uart.cmd('0')
            break

        elif ev == "-LIGHT-OBJECT_DETECT-" or ev == '\r':

            obj_distances = []
            light_hits    = []
            try:
                mask_obj   = int(vals["-DISTANCE-"])
            except:
                mask_obj   = OBJ_MAX_RANGE_CM
            mask_light = 50

            uart.cmd('X')
            angle_start = read_float_line()
            angle_end = read_float_line()

            cnt = 0
            held = 0
            STABILIZE_COUNT = 5
            while True:
                win.refresh()
                d = read_int_line()
                if d is None:
                    continue
                if d == 9999:
                    break

                idx, l1_raw = measure_two_ldr_samples()
                light_distance = idx + 1

                if cnt < STABILIZE_COUNT:
                    obj_distances.append(0)
                    light_hits.append(0)
                    cnt += 1
                    continue

                if d > int(mask_obj):
                    ui_print(win, "-OUTPUT-", f"Measured Distance: {d} CM", append=True)
                    ui_print_color(win, "-OUTPUT-", " (MASKED) ", "red_text", "red")
                    obj_distances.append(0)
                else:
                    ui_print(win, "-OUTPUT-", f"Measured Distance: {d} CM", append=True)
                    ui_print_color(win, "-OUTPUT-", " (OK) ", "green_text", "green")
                    obj_distances.append(d)

                ui_print(win, "-OUTPUT-", f"  ,  Estimate Light Distance (LDR1): {light_distance} CM", append=True)

                if l1_raw < LIGHT_LDR1_MAX_COUNTS:
                    ui_print_color(win, "-OUTPUT-", " - LIGHT DETECTED", "green_text", "green")
                    if light_distance > int(mask_light) or light_distance == 0:
                        light_hits.append(0)
                        held = 0
                        ui_print_color(win, "-OUTPUT-", " (MASKED) \n", "red_text", "red")
                    else:
                        light_hits.append(light_distance if held >= 1 else 0)
                        ui_print(win, "-OUTPUT-", "\n", append=True)
                        held = min(held + 1, LIGHT_REQUIRED_CONSECUTIVE)
                else:
                    ui_print_color(win, "-OUTPUT-", " (NOISE) \n", "red_text", "red")
                    held = 0
                    light_hits.append(0)

                cnt += 1

            degrees = degree_array_between(len(obj_distances), angle_start, angle_end)
            ui_print(win, "-OUTPUT-", f"Distance array: {obj_distances}\n", append=True)
            ui_print(win, "-OUTPUT-", f"Lights array (raw hits): {light_hits}\n", append=True)
            ui_print(win, "-OUTPUT-", f"Degree array: {degrees}\n", append=True)

            # >>> NEW: Extract objects from the distance data
            objs = extract_objects(obj_distances, degrees)
            ui_print(win, "-OUTPUT-", f"\nDetected {len(objs)} object(s):\n", append=True)
            for k, o in enumerate(objs, 1):
                ui_print(
                    win, "-OUTPUT-",
                    f"{k}) ρ={o['rho']:.0f} cm, φ={o['phi']:.0f}°, l={o['width']:.0f} cm"
                    f"  [span {o['a_min']:.1f}–{o['a_max']:.1f}°, {o['count']} samples]\n",
                    append=True
                )

            plot_objects_and_lights_semicircle(objs, light_hits, degrees, "Scanner Map")

            win["-LIGHT-OBJECT_DETECT-"].update(disabled=False)
            win["-BACK-"].update(disabled=False)

    win.close()

# ---------------------- File Mode Helpers -------------------------- #
class FileModeError(Exception):
    """Raised when file mode operations fail."""


@dataclass
class FileEntry:
    index: int
    file_type: str
    size: int
    name: str

    @property
    def type_label(self) -> str:
        return "Script" if self.file_type == FILE_TYPE_SCRIPT else "Text"


SCRIPT_OPCODE_DESCRIPTIONS = {
    '1': "Increment char on LCD from 0 to 'x'",
    '2': "Decrement char on LCD from 'x' to 0",
    '3': "Right rotating char on LCD Screen",
    '4': "Setting delay value",
    '5': "Clearing LCD screen",
    '6': "Moving sensor to specific angle and measure distance",
    '7': "Scanning environment from angle1 to angle2",
    '8': "MSP goes back to sleep mode"
}


def sanitize_file_name(path: str) -> str:
    base = Path(path).stem.strip()
    filtered = ''.join(c for c in base if c.isalnum() or c in (' ', '-', '_'))
    if not filtered:
        filtered = "FILE"
    return filtered[:FILE_NAME_MAX_LEN]


def file_mode_expect_byte(expected: bytes, stage: str, timeout: Optional[float] = None) -> bytes:
    deadline = None
    wait_timeout = timeout or FILE_OP_TIMEOUT
    if wait_timeout is not None:
        deadline = time.time() + wait_timeout

    while True:
        remaining = None
        if deadline is not None:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise FileModeError(f"Timeout waiting for {expected!r} during {stage}")

        byte = uart.read_byte(timeout=remaining if deadline is not None else wait_timeout)
        if byte is None:
            raise FileModeError(f"Timeout waiting for {expected!r} during {stage}")
        if byte in (b'\n', b'\r'):
            continue
        if byte != expected:
            raise FileModeError(f"Expected {expected!r} during {stage}, received {byte!r}")
        return byte


def file_mode_expect_one_of(options, stage: str, timeout: Optional[float] = None) -> bytes:
    byte = uart.read_byte(timeout=timeout or FILE_OP_TIMEOUT)
    if byte not in options:
        raise FileModeError(f"Expected one of {options!r} during {stage}, received {byte!r}")
    return byte


def ensure_file_mode(*, reset: bool = False, settle: float = 0.35) -> None:
    uart.reset_buffers(flush_output=True)
    if reset:
        uart.cmd('0')
        if settle > 0:
            time.sleep(settle)
    uart.reset_buffers()


def file_mode_request_directory(retries: int = 2,
                                *,
                                settle_delay: float = 0.35) -> List[FileEntry]:
    last_error: Optional[Exception] = None

    for attempt in range(retries + 1):
        try:
            if settle_delay < 0:
                settle_delay = 0.0
            if attempt > 0:
                ensure_file_mode(reset=True, settle=max(settle_delay, 0.5))

            uart.reset_buffers()
            uart.cmd('L')
            file_mode_expect_byte(b'l', "directory handshake")
            header = uart.read_until_byte(b'L', timeout=FILE_OP_TIMEOUT)
            if header != b'L':
                raise FileModeError("Directory header not received")

            count_byte = uart.read_byte(timeout=FILE_OP_TIMEOUT)
            if count_byte is None:
                raise FileModeError("Timeout waiting for directory count")
            count = count_byte[0]

            entries: List[FileEntry] = []
            for _ in range(count):
                idx_b = uart.read_byte(timeout=FILE_OP_TIMEOUT)
                type_b = uart.read_byte(timeout=FILE_OP_TIMEOUT)
                length_b = uart.read_exact(2, timeout=FILE_OP_TIMEOUT)
                name_len_b = uart.read_byte(timeout=FILE_OP_TIMEOUT)
                if None in (idx_b, type_b, length_b, name_len_b):
                    raise FileModeError("Directory response truncated")

                idx = idx_b[0]
                file_type = type_b.decode('ascii', errors='ignore') or FILE_TYPE_TEXT
                size = length_b[0] | (length_b[1] << 8)
                name_len = name_len_b[0]
                name_bytes = uart.read_exact(name_len, timeout=FILE_OP_TIMEOUT) if name_len else b''
                if name_len and not name_bytes:
                    raise FileModeError("Directory name truncated")
                name = name_bytes.decode('ascii', errors='ignore') if name_bytes else ''
                entries.append(FileEntry(index=idx, file_type=file_type, size=size, name=name))

            return entries

        except FileModeError as err:
            last_error = err
            if attempt >= retries:
                raise

            uart.reset_buffers(flush_output=True)

    raise last_error or FileModeError("Directory request failed")


def file_mode_upload_file(file_type: str, name: str, payload: bytes) -> int:
    if file_type not in (FILE_TYPE_SCRIPT, FILE_TYPE_TEXT):
        raise FileModeError("Unsupported file type")

    trimmed_name = name[:FILE_NAME_MAX_LEN]
    payload_len = len(payload)
    if payload_len == 0:
        raise FileModeError("Payload is empty")
    if payload_len > FILE_MAX_PAYLOAD:
        raise FileModeError(f"Payload too large ({payload_len} > {FILE_MAX_PAYLOAD})")

    uart.cmd('N')
    file_mode_expect_byte(b'n', "upload start")

    uart.write_bytes(file_type.encode('ascii'))
    ack = file_mode_expect_one_of([b's', b't', b'E'], "type confirmation")
    expected_ack = b's' if file_type == FILE_TYPE_SCRIPT else b't'
    if ack == b'E':
        raise FileModeError("MSP430 rejected file type")
    if ack != expected_ack:
        raise FileModeError("Unexpected file type acknowledgement from MSP430")

    uart.write_bytes(bytes([len(trimmed_name)]))
    if trimmed_name:
        uart.write_bytes(trimmed_name.encode('ascii'))

    uart.write_bytes(bytes([payload_len & 0xFF, (payload_len >> 8) & 0xFF]))
    ready = file_mode_expect_one_of([b'r', b'E'], "allocation", timeout=FILE_OP_TIMEOUT + 0.5)
    if ready == b'E':
        raise FileModeError("MCU could not allocate flash (disk full)")

    for offset in range(0, payload_len, 32):
        uart.write_bytes(payload[offset:offset + 32])
        time.sleep(0.01)

    completion_timeout = FILE_OP_TIMEOUT + max(3.0, payload_len / 40.0)
    result = file_mode_expect_one_of([b'K', b'E'], "upload completion", timeout=completion_timeout)
    if result != b'K':
        raise FileModeError("Upload failed on MSP430")
    return payload_len


def prepare_script_payload(file_path: str) -> Tuple[str, bytes]:
    if not file_path:
        raise FileModeError("Choose a script file first")
    with open(file_path, 'r', encoding='utf-8', errors='ignore') as fh:
        raw = fh.read()
    encoded = command_encoder(raw)
    payload = encoded.encode('ascii', errors='ignore')
    if not payload:
        raise FileModeError("Script file produced an empty payload")
    if len(payload) > FILE_MAX_PAYLOAD:
        raise FileModeError(f"Script payload exceeds {FILE_MAX_PAYLOAD} bytes")
    return sanitize_file_name(file_path), payload


def prepare_text_payload(file_path: str) -> Tuple[str, bytes]:
    if not file_path:
        raise FileModeError("Choose a text file first")
    with open(file_path, 'r', encoding='utf-8', errors='ignore') as fh:
        raw = fh.read()
    normalized = raw.replace('\r\n', '\n').replace('\r', '\n')
    payload = normalized.encode('ascii', errors='replace')
    if not payload:
        raise FileModeError("Selected text file is empty")
    if len(payload) > FILE_MAX_PAYLOAD:
        raise FileModeError(f"Text payload exceeds {FILE_MAX_PAYLOAD} bytes")
    return sanitize_file_name(file_path), payload


def file_mode_execute_script(entry: FileEntry, window: sg.Window):
    if entry.file_type != FILE_TYPE_SCRIPT:
        raise FileModeError("Select a script entry to execute")

    uart.cmd('P')
    file_mode_expect_byte(b'p', "script execute handshake")
    uart.write_bytes(bytes([entry.index]))

    ui_print(window, "-FILE-LOG-", f"Executing script '{entry.name}'...\n")
    while True:
        window.refresh()
        incoming = uart.read_byte(timeout=FILE_OP_TIMEOUT + 2.0)
        if incoming is None:
            raise FileModeError("Timeout waiting for script opcode/ack")
        if incoming in (b'\n', b'\r'):
            continue
        if incoming == b'W':
            continue
        if incoming == b'K':
            ui_print(window, "-FILE-LOG-", "Script execution completed successfully.\n")
            break
        if incoming == b'e':
            raise FileModeError("Selected entry is not a script on MCU")
        if incoming == b'E':
            raise FileModeError("MCU reported script execution failure")

        opcode = incoming.decode('ascii', errors='ignore')
        description = SCRIPT_OPCODE_DESCRIPTIONS.get(opcode, "Unknown opcode")
        ui_print_color(window, "-FILE-LOG-", f"Opcode {opcode}: ", "blue_text", "blue")
        ui_print(window, "-FILE-LOG-", f"{description}\n")

        if opcode == '6':
            distance = read_int_line()
            angle = read_int_line()
            if distance is None or angle is None:
                continue
            ui_print(window, "-FILE-LOG-", f"servo_deg -> Angle: {angle}° | Distance: {distance} cm\n")
            window.refresh()
        elif opcode == '7':
            distance_arr: List[int] = []
            angle1 = read_int_line()
            angle2 = read_int_line()
            if angle1 is None or angle2 is None:
                continue
            ui_print(window, "-FILE-LOG-", f"servo_scan -> {angle1}° to {angle2}°\n")
            step_units = 32
            current_units = (angle1 * 10) + 100
            angle_samples: List[float] = []
            while True:
                value = read_int_line()
                if value is None:
                    continue
                if value == 999:
                    break
                current_units += step_units
                angle_now = (current_units - 100) / 10.0
                distance_arr.append(value)
                angle_samples.append(angle_now)
                ui_print(window, "-FILE-LOG-", f"  Angle {angle_now:6.1f}° -> Distance {value:4d} cm\n")
                window.refresh()

            rounded_angles = [round(a, 1) for a in angle_samples]
            ui_print(window, "-FILE-LOG-", f"Captured {len(distance_arr)} sample(s).\n")
            ui_print(window, "-FILE-LOG-", f"Distances: {distance_arr}\n")
            ui_print(window, "-FILE-LOG-", f"Angles: {rounded_angles}\n")
            # if distance_arr:
            #     ui_print(window, "-FILE-LOG-", "Graph omitted for servo_scan per latest requirements.\n")
        elif opcode == '8':
            ui_print(window, "-FILE-LOG-", "Script requested sleep; awaiting MCU completion...\n")


def command_encoder(data_str):
    """Encode script commands into hex format for MCU"""
    command_dict = {
        "inc_lcd": 0x01,
        "dec_lcd": 0x02,
        "rra_lcd": 0x03,
        "set_delay": 0x04,
        "clear_lcd": 0x05,
        "servo_deg": 0x06,
        "servo_scan": 0x07,
        "sleep": 0x08
    }

    translated_string = ""
    lines = data_str.split('\n')
    for line in lines:
        line = line.strip()
        if line:
            parts = line.split(' ', 1)
            command = parts[0]
            args = parts[1] if len(parts) > 1 else ""
            hex_value = command_dict.get(command)
            if hex_value is not None:
                opcode = hex(hex_value)[2:].zfill(2)
                hex_args = ''
                if args:
                    hex_args_list = [hex(int(arg))[2:].zfill(2).upper() for arg in args.split(',')]
                    hex_args = ''.join(hex_args_list)
                translated_string += opcode + hex_args + '\n'
    return translated_string


def open_file_management_window():
    working_directory = Path(r"C:/Users/matma/workspace_v7/the_final/Scripts")

    layout = [
        [sg.Text("Final Lab", font=("Segoe UI", 12, "bold"), text_color="black", background_color="#FFFFFF")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 10), text_color="black", background_color="#FFFFFF")],
    [sg.Text("Choose a TXT file to upload:", font=('Segoe UI', 10), text_color="black", background_color="#FFFFFF")],
        [sg.InputText(key="-FILE_PATH-", size=(70, 1)),
         sg.FileBrowse(initial_folder=str(working_directory), file_types=[("Text Files", "*.txt"), ("All Files", "*.*")], button_color='#000000')],
        [sg.Button("Refresh Directory", key="-REFRESH-", button_color='#000000'),
         sg.Button("Upload Script", key="-UPLOAD_SCRIPT-", button_color='#000000'),
         sg.Button("Upload Text", key="-UPLOAD_TEXT-", button_color='#000000'),
         sg.Button("Calibrate LDR", key="-CALIBRATE_LIGHT-", button_color='#000000'),
         sg.Button("Execute Script", key="-EXECUTE-", button_color='#000000'),
         sg.Button("Back", button_color='#000000', key="-BACK-")],
        [sg.Table(values=[], headings=["Index", "Type", "Size", "Name"], key="-FILE_TABLE-",
                  auto_size_columns=False, col_widths=[6, 10, 10, 40], justification='left',
                  enable_events=True, num_rows=10, expand_x=True, expand_y=False,
                  select_mode=sg.TABLE_SELECT_MODE_BROWSE)],
    [sg.Text('', key='-FILE-STATUS-', font=('Segoe UI', 10), size=(60, 1), text_color="black", background_color="#FFFFFF")],
    [sg.Output(key="-FILE-LOG-", size=(75, 18), text_color="black", background_color="#FFFFFF",
           expand_x=True, expand_y=True)]
    ]

    window = sg.Window("File Mode", layout, background_color='#FFFFFF', font=('Segoe UI', 10),
                       resizable=True, return_keyboard_events=True, finalize=True)
    window.bind("<Escape>", "-ESCAPE-")

    entries: List[FileEntry] = []

    def set_buttons(enabled: bool):
        for key in ("-REFRESH-", "-UPLOAD_SCRIPT-", "-UPLOAD_TEXT-", "-CALIBRATE_LIGHT-", "-EXECUTE-", "-BACK-"):
            window[key].update(disabled=not enabled)

    def refresh_directory(*, initial: bool = False):
        nonlocal entries
        try:
            settle = 0.4 if initial else 0.0
            if initial:
                ensure_file_mode(reset=True, settle=max(0.6, settle))
            entries = file_mode_request_directory(settle_delay=settle)
            table_data = [[e.index, e.type_label, e.size, e.name] for e in entries]
            window["-FILE_TABLE-"].update(values=table_data)
            window['-FILE-STATUS-'].update(f"Device files: {len(entries)}")
        except FileModeError as err:
            ui_print(window, "-FILE-LOG-", f"Directory error: {err}\n")
            window['-FILE-STATUS-'].update("Directory refresh failed")

    refresh_directory(initial=True)

    while True:
        event, values = window.read()
        if event in (sg.WIN_CLOSED, "-BACK-", "-ESCAPE-"):
            uart.cmd('0')
            break

        if event == "-REFRESH-":
            refresh_directory()
            continue

        if event == "-FILE_TABLE-":
            selected = values.get("-FILE_TABLE-", [])
            if selected:
                entry = entries[selected[0]]
                window['-FILE-STATUS-'].update(f"Selected [{entry.index}] {entry.name} ({entry.type_label}, {entry.size} bytes)")
            continue

        try:
            if event == "-UPLOAD_SCRIPT-":
                set_buttons(False)
                name, payload = prepare_script_payload(values.get("-FILE_PATH-"))
                ui_print(window, "-FILE-LOG-", f"Uploading script '{name}' ({len(payload)} bytes)...\n")
                file_mode_upload_file(FILE_TYPE_SCRIPT, name, payload)
                ui_print(window, "-FILE-LOG-", "Upload complete.\n")
                refresh_directory()
            elif event == "-UPLOAD_TEXT-":
                set_buttons(False)
                name, payload = prepare_text_payload(values.get("-FILE_PATH-"))
                ui_print(window, "-FILE-LOG-", f"Uploading text '{name}' ({len(payload)} bytes)...\n")
                file_mode_upload_file(FILE_TYPE_TEXT, name, payload)
                ui_print(window, "-FILE-LOG-", "Upload complete.\n")
                refresh_directory()
            elif event == "-CALIBRATE_LIGHT-":
                set_buttons(False)
                def log_fn(msg):
                    ui_print(window, "-FILE-LOG-", msg)

                log_fn("Switching to Light Detector mode for calibration...\n")
                uart.reset_buffers(flush_output=True)
                uart.cmd('0')
                time.sleep(0.3)
                uart.cmd('3')
                time.sleep(0.3)

                try:
                    collect_light_calibration(log_fn)
                finally:
                    log_fn("Returning to File Mode...\n")
                    uart.reset_buffers(flush_output=True)
                    uart.cmd('0')
                    time.sleep(0.3)
                    uart.cmd('5')
                    time.sleep(0.4)

                refresh_directory()
                continue
            elif event == "-EXECUTE-":
                selected = values.get("-FILE_TABLE-", [])
                if not selected:
                    raise FileModeError("Select a script entry first")
                entry = entries[selected[0]]
                set_buttons(False)
                file_mode_execute_script(entry, window)
                refresh_directory()
        except FileModeError as err:
            ui_print(window, "-FILE-LOG-", f"Error: {err}\n")
        finally:
            set_buttons(True)

    window.close()

# ------------------------------- Main Shell -------------------------------- #
def main():
    global uart
    uart = Link(PORT_NAME, BAUD_RATE)

    menu = [
        [sg.Text("Final Lab", font=("Segoe UI", 14, "bold"), background_color="#FFFFFF", text_color="black")],
        [sg.Text("Submitted by: Matty Rotman and Hagai Josef", font=("Segoe UI", 11), background_color="#FFFFFF", text_color="black")],
        [sg.Button('Object Detector System', key='Object Detector System'),
         sg.Button('Telemeter', key='Telemeter'),
         sg.Button('Light Sources Detector System', key='Light Sources Detector System')],
        [sg.Button('Light Sources and Objects Detector System', key='Light Sources and Objects Detector System'),
         sg.Button('File Mode', key='File Mode'),
         sg.Button('Exit', key='Exit')]
    ]

    root = sg.Window("Final Project System", menu, background_color="#FFFFFF")

    # ensure MCU is at main menu and buffers are clean
    uart.reset_buffers(flush_output=True)
    uart.cmd('0')
    time.sleep(0.2)
    uart.reset_buffers()
    # To persist: write_calibration(expand_calibration_array(msp_calib, 50))

    while True:
        ev, vals = root.read()
        if ev in (sg.WIN_CLOSED, 'Exit'):
            uart.cmd('Q')
            break
        elif ev == 'Object Detector System':
            uart.cmd('1')
            ui_objects_scan()
        elif ev == 'Telemeter':
            uart.cmd('2')
            ui_telemeter()
        elif ev == 'Light Sources Detector System':
            uart.cmd('3')
            ui_light_scan()
        elif ev == 'Light Sources and Objects Detector System':
            uart.cmd('4')
            ui_light_object_scan()
        elif ev == 'File Mode':
            open_file_management_window()
        else:
            print('You entered ', vals[0] if vals else '')

    root.close()

if __name__ == '__main__':
    main()
