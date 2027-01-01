"""Ball balancer app for esp32_firmware: full-screen camera, live position plot, PID tuning. The ball is held at the
plate center.

    python esp32_firmware/view.py --port COM7    (close the Arduino Serial Monitor first)

Picture: cyan circle / green cross = ball found by the ESP32, yellow line = its recent path,
small red square = plate center (control.h) with the deadband size (control.cpp),
green pixels = pass the orange test (CR_MIN, CB_MAX, Y_MIN below). Left click = print Y, cb, cr there.
PID boxes: Save (or Enter) sends "P kp ki kd alpha beta phi_off" live and writes them into pid.c
(start values are read from pid.c, so they stay next time; flash once to keep them after an ESP32 reset).
Settings button: the plate holds its startup pose (90, 90, 90 + offsets) and ignores the ball until you leave;
the sliders / buttons move each servo offset live ("L on o1 o2 o3"), Save writes them into control.cpp.
LOG box: every frame's ball x, y (half pixels) and ms since the previous frame, from the picture headers.
Keys (outside the boxes): m toggle mask, F11 full screen, Esc leave full screen, q quit.
"""

from __future__ import annotations

import argparse
import collections
import math
import os
import re
import time
import tkinter as tk

import cv2
import numpy as np
import serial


MAGIC = b"##YUV "
WINDOW = "Ball Balancer"

# Camera settings sent on open ("S" command). LIGHT: 0 auto WB, 1 sunny, 2 cloudy, 3 office, 4 home;
# a fixed one that keeps the white plate's cb/cr near 0 makes the orange test stable.
BRIGHTNESS = -2
CONTRAST = 2
SATURATION = 0
EXPOSURE = 82
GAIN = 2
WHITEBAL = 1
AUTO_EXPOSURE = 0
LIGHT = 0

# Orange test, sent on open, same as cr_min, cb_max, y_min in cam.cpp
CR_MIN = 20
CB_MAX = -8
Y_MIN = 40

# PID gains live in pid.c ("static volatile float kp = 0.0053f;"): read on open, written by Save
PID_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pid.c")
PID_NAMES = ("kp", "ki", "kd", "alpha", "beta", "phi_off")
PID_LINE = r"(static volatile float {} = )([-+0-9.eE]+)f;"

# Servo offsets live in control.cpp ("volatile float servo_offset_deg[3] = {0.0f, 0.0f, 0.0f};")
CONTROL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "control.cpp")
OFFSET_LINE = r"(volatile float servo_offset_deg\[3\] = \{)([^}]*)(\};)"
OFFSET_RANGE = 15.0   # slider range, degrees (the firmware clamps at 30)
SERVO_NAMES = ("servo 1 (120 arm)", "servo 2 (+x arm)", "servo 3 (240 arm)")


# Plate center and deadband in half pixels, read from the firmware source so the red square matches it
def source_text(file):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), file), encoding="utf-8") as f:
        return f.read()


def source_int(file, pattern):
    return int(re.search(pattern, source_text(file)).group(1))


CENTER_X2 = source_int("control.h", r"int center_x = (-?\d+);")
CENTER_Y2 = source_int("control.h", r"int center_y = (-?\d+);")
DEADBAND2 = source_int("control.cpp", r"int deadband = (\d+);")

PLOT_MS = 10000   # plot window
TRAIL_MS = 1500   # yellow path on the picture

# Look
BG = "#101418"
PANEL_BG = "#181e24"
FG = "#e6edf3"
MUTED = "#8b98a5"
ACCENT = "#3fb950"
X_COLOR = "#ff9f43"
Y_COLOR = "#48c6ef"
FONT = "Segoe UI"
PANEL_W = 380


def parse_args():
    parser = argparse.ArgumentParser(description="ESP32 ball balancer app")
    parser.add_argument("--port", required=True, help="COM port from Arduino Tools, Port")
    parser.add_argument("--baud", type=int, default=1500000)
    return parser.parse_args()


def camera_command():
    return (
        f"S {BRIGHTNESS} {CONTRAST} {SATURATION} {EXPOSURE} {GAIN} "
        f"{WHITEBAL} {AUTO_EXPOSURE} {LIGHT}\n"
    ).encode()


def orange_command(cr_min, cb_max, y_min):
    return f"O {cr_min} {cb_max} {y_min}\n".encode()


def pid_command(values):
    return ("P " + " ".join(f"{v:.6g}" for v in values) + "\n").encode()


def pid_load():
    with open(PID_FILE, encoding="utf-8", newline="") as f:
        src = f.read()
    return [float(re.search(PID_LINE.format(name), src).group(2)) for name in PID_NAMES]


def pid_save(values):
    with open(PID_FILE, encoding="utf-8", newline="") as f:
        src = f.read()
    for name, value in zip(PID_NAMES, values):
        text = f"{value:.6g}"
        if not any(ch in text for ch in ".e"):
            text += ".0"  # C needs 0.0f, not 0f
        src, count = re.subn(PID_LINE.format(name), lambda m: f"{m.group(1)}{text}f;", src)
        if count != 1:
            raise ValueError(f"{name} not found once in pid.c")
    with open(PID_FILE, "w", encoding="utf-8", newline="") as f:
        f.write(src)


def level_command(on, offsets):
    return ("L %d " % int(on) + " ".join(f"{v:.3f}" for v in offsets) + "\n").encode()


def offsets_load():
    with open(CONTROL_FILE, encoding="utf-8", newline="") as f:
        inner = re.search(OFFSET_LINE, f.read()).group(2)
    values = [float(v.strip().rstrip("fF")) for v in inner.split(",")]
    if len(values) != 3:
        raise ValueError("servo_offset_deg needs 3 values in control.cpp")
    return values


def offsets_save(values):
    with open(CONTROL_FILE, encoding="utf-8", newline="") as f:
        src = f.read()
    text = ", ".join(f"{v:.2f}f" for v in values)
    src, count = re.subn(OFFSET_LINE, lambda m: f"{m.group(1)}{text}{m.group(3)}", src)
    if count != 1:
        raise ValueError("servo_offset_deg not found once in control.cpp")
    with open(CONTROL_FILE, "w", encoding="utf-8", newline="") as f:
        f.write(src)


def settings_panel(parent, port):
    """Settings toggle + per-servo offset sliders (0.01 deg steps) and fine buttons. Sends the control.cpp offsets
    on open (settings off)."""
    active = tk.BooleanVar(value=False)
    offsets = [tk.DoubleVar(value=v) for v in offsets_load()]
    box = tk.Frame(parent, bg=PANEL_BG)
    box.pack(fill="x", padx=16)
    body = tk.Frame(box, bg=PANEL_BG)  # shown only while in settings
    status = tk.Label(body, text="", anchor="w", bg=PANEL_BG, font=(FONT, 10))

    def send(*_args):
        try:
            values = [round(v.get(), 2) for v in offsets]
        except tk.TclError:  # a box holds text that is not a number yet
            return
        port.write(level_command(active.get(), values))

    def toggle():
        active.set(not active.get())
        if active.get():
            toggle_button.config(text="Exit settings", bg="#d29922")
            body.pack(fill="x", pady=(6, 0))
            status.config(text="plate held at 90 / 90 / 90 + offset, ball ignored", fg=MUTED)
        else:
            toggle_button.config(text="Settings", bg="#21262d")
            body.pack_forget()
        send()

    def nudge(var, step):
        var.set(round(min(max(var.get() + step, -OFFSET_RANGE), OFFSET_RANGE), 2))

    def save():
        try:
            offsets_save([round(v.get(), 2) for v in offsets])
        except (ValueError, tk.TclError) as e:
            status.config(text=str(e), fg="#f85149")
            return
        status.config(text="saved to control.cpp (flash to keep after reset)", fg=ACCENT)

    toggle_button = tk.Button(box, text="Settings", width=14, command=toggle, bg="#21262d", fg=FG, relief="flat",
                              activebackground="#30363d", font=(FONT, 10, "bold"))
    toggle_button.pack(anchor="w")
    small = dict(bg="#21262d", fg=FG, relief="flat", activebackground="#30363d", font=(FONT, 9), width=5)
    for name, var in zip(SERVO_NAMES, offsets):
        row = tk.Frame(body, bg=PANEL_BG)
        row.pack(fill="x", pady=(6, 0))
        tk.Label(row, text=name, bg=PANEL_BG, fg=FG, font=(FONT, 10), anchor="w", width=16).pack(side="left")
        entry = tk.Entry(row, textvariable=var, width=7, font=("Consolas", 11), bg="#0d1117", fg=FG,
                         insertbackground=FG, relief="flat", justify="right")
        entry.pack(side="left")
        tk.Label(row, text="deg", bg=PANEL_BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(2, 0))
        tk.Scale(body, variable=var, from_=-OFFSET_RANGE, to=OFFSET_RANGE, resolution=0.01, orient="horizontal",
                 showvalue=False, length=PANEL_W - 40, bg=PANEL_BG, troughcolor="#0d1117", highlightthickness=0,
                 activebackground="#1f6feb", sliderlength=18).pack(fill="x")
        buttons = tk.Frame(body, bg=PANEL_BG)
        buttons.pack(fill="x")
        for step in (-0.1, -0.01, 0.01, 0.1):
            tk.Button(buttons, text=f"{step:+g}", command=lambda v=var, d=step: nudge(v, d), **small).pack(
                side="left", padx=(0, 4))
        var.trace_add("write", send)
    tk.Button(body, text="Save offsets", width=14, command=save, bg="#238636", fg="white", relief="flat",
              activebackground="#2ea043", font=(FONT, 10, "bold")).pack(anchor="w", pady=(8, 0))
    status.pack(fill="x", pady=(2, 0))
    send()


def heading(parent, text):
    tk.Label(parent, text=text, bg=PANEL_BG, fg=MUTED, font=(FONT, 10, "bold"), anchor="w").pack(
        fill="x", padx=16, pady=(16, 4))


def pid_panel(parent, port):
    """Boxes for the gains and a Save button (or Enter: send + write pid.c), in parent. Sends the pid.c values on open."""
    box = tk.Frame(parent, bg=PANEL_BG)
    box.pack(fill="x", padx=16)
    entries = []
    for row, (name, value) in enumerate(zip(PID_NAMES, pid_load())):
        tk.Label(box, text=name, width=7, anchor="e", bg=PANEL_BG, fg=FG, font=(FONT, 11)).grid(row=row, column=0)
        entry = tk.Entry(box, width=14, font=(FONT, 11), bg="#0d1117", fg=FG, insertbackground=FG, relief="flat")
        entry.insert(0, f"{value:.6g}")
        entry.grid(row=row, column=1, padx=8, pady=2, sticky="we")
        entries.append(entry)
    status = tk.Label(box, text="", anchor="w", bg=PANEL_BG, font=(FONT, 10))
    status.grid(row=len(PID_NAMES) + 1, column=0, columnspan=2, sticky="we")

    def send(_event=None):
        try:
            values = [float(entry.get()) for entry in entries]
        except ValueError:
            status.config(text="not a number", fg="#f85149")
            return None
        if not all(math.isfinite(v) for v in values):
            status.config(text="not a number", fg="#f85149")
            return None
        port.write(pid_command(values))
        status.config(text="sent", fg=ACCENT)
        return values

    def save(_event=None):
        values = send()
        if values is not None:
            pid_save(values)
            status.config(text="sent + saved to pid.c", fg=ACCENT)

    tk.Button(box, text="Save", width=10, command=save, bg="#238636", fg="white", relief="flat",
              activebackground="#2ea043", font=(FONT, 10, "bold")).grid(
        row=len(PID_NAMES), column=0, columnspan=2, pady=6)
    for entry in entries:
        entry.bind("<Return>", save)
    send()


def to_photo(bgr):
    """OpenCV picture -> Tk image (raw PPM: fast, no extra packages)."""
    height, width = bgr.shape[:2]
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    return tk.PhotoImage(data=b"P6 %d %d 255\n" % (width, height) + rgb.tobytes(), format="PPM")


def take_frame(buf: bytearray):
    """Next complete, checksum-valid picture in buf: (yuyv, fit, samples) or None.
    samples: every frame's (ms, x2, y2, found) since the previous picture (empty from older firmware)."""
    while True:
        start = buf.find(MAGIC)
        if start < 0:
            if len(buf) > 64:
                del buf[:-64]
            return None
        if start > 0:
            del buf[:start]

        newline = buf.find(b"\n", len(MAGIC))
        if newline < 0:
            if len(buf) > 2048:  # no header is this long: junk
                del buf[: len(MAGIC)]
                continue
            return None

        try:
            parts = [int(part) for part in buf[len(MAGIC) : newline].split()]
        except ValueError:
            del buf[: len(MAGIC)]
            continue
        if len(parts) == 8:
            parts.append(0)  # older firmware: no samples
        if len(parts) < 9 or len(parts) != 9 + 4 * parts[8]:
            del buf[: len(MAGIC)]
            continue

        width, height, crc = parts[:3]
        if not 8 <= width <= 1600 or not 8 <= height <= 1200 or width % 2:
            del buf[: len(MAGIC)]
            continue

        payload = newline + 1
        end = payload + width * height * 2
        if len(buf) < end:
            return None

        yuyv = np.frombuffer(buf[payload:end], dtype=np.uint8).copy()
        del buf[:end]
        total = int(yuyv.sum(dtype=np.uint64)) & 0xFFFFFFFF
        if total != crc:
            continue
        found, x2, y2, r2, count = parts[3:8]
        fit = {"found": found == 1, "x2": x2, "y2": y2, "r2": r2, "count": count}
        rest = parts[9:]
        samples = [(rest[i], rest[i + 1], rest[i + 2], rest[i + 3] == 1) for i in range(0, len(rest), 4)]
        return yuyv.reshape(height, width, 2), fit, samples


def orange_mask(yuyv, cr_min, cb_max, y_min):
    """Orange test, same rule as the ESP32."""
    height, width = yuyv.shape[:2]
    quads = yuyv.reshape(height, width // 2, 4).astype(np.int16)
    color = (quads[:, :, 3] - 128 >= cr_min) & (quads[:, :, 1] - 128 <= cb_max)
    color = np.repeat(color, 2, axis=1)
    return color & (yuyv[:, :, 0] >= y_min)


def color_at(yuyv, x, y):
    """Mean Y, cb, cr of the 5x5 pixels around (x, y)."""
    height, width = yuyv.shape[:2]
    y0, y1 = max(0, y - 2), min(height, y + 3)
    x0 = max(0, x - 2) & ~1  # even: U in even columns, V in odd
    x1 = min(width, x0 + 6)
    patch = yuyv[y0:y1, x0:x1].astype(np.float64)
    return patch[:, :, 0].mean(), patch[:, 0::2, 1].mean() - 128, patch[:, 1::2, 1].mean() - 128


def screen(value, scale):
    """Image pixel -> picture pixel."""
    return int(round((value + 0.5) * scale))


def render(yuyv, fit, history, mask, click, max_w, max_h):
    """Camera picture scaled to fit max_w x max_h, with center + deadband, recent path and ball. Returns (bgr, scale)."""
    height, width = yuyv.shape[:2]
    scale = max(1.0, min(max_w / width, max_h / height))
    show = cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)
    if mask:
        show[orange_mask(yuyv, CR_MIN, CB_MAX, Y_MIN)] = (0, 255, 0)
    show = cv2.resize(show, (int(width * scale), int(height * scale)), interpolation=cv2.INTER_LINEAR)
    thick = max(1, round(scale / 3))

    def pt(x2, y2):
        return screen(x2 / 2, scale), screen(y2 / 2, scale)

    cx, cy = pt(CENTER_X2, CENTER_Y2)
    half = max(2, round(DEADBAND2 / 2 * scale))  # fixed at the plate center
    cv2.rectangle(show, (cx - half, cy - half), (cx + half, cy + half), (0, 0, 255), thick)
    if history:
        end = history[-1][0]
        trail = [pt(s[1], s[2]) for s in history if s[3] and s[0] >= end - TRAIL_MS]
        if len(trail) >= 2:
            cv2.polylines(show, [np.array(trail, np.int32)], False, (0, 230, 255), thick, cv2.LINE_AA)
    if fit["found"]:
        bx, by = pt(fit["x2"], fit["y2"])
        cv2.circle(show, (bx, by), round(fit["r2"] / 2 * scale), (255, 255, 0), thick, cv2.LINE_AA)
        cv2.drawMarker(show, (bx, by), (0, 255, 0), cv2.MARKER_CROSS, round(5 * scale), thick)
    else:
        cv2.putText(show, "BALL LOST", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3, cv2.LINE_AA)
    if click:
        cv2.putText(show, click, (12, show.shape[0] - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2,
                    cv2.LINE_AA)
    return show, scale


def draw_plot(plot, history):
    """Error x, y (ball - plate center, half pixels) over the last PLOT_MS, deadband shaded."""
    plot.delete("all")
    width, height = int(plot["width"]), int(plot["height"])
    if not history:
        return
    start = history[-1][0] - PLOT_MS
    points = [s for s in history if s[0] >= start]
    errors = [abs(v) for s in points if s[3] for v in (s[1] - s[4], s[2] - s[5])]
    span = max([2 * DEADBAND2, 20] + errors) * 1.1

    def py(error):
        return height / 2 - error / span * (height / 2 - 4)

    def px(ms):
        return (ms - start) / PLOT_MS * width

    plot.create_rectangle(0, py(DEADBAND2), width, py(-DEADBAND2), fill="#3a1d1d", outline="")
    plot.create_line(0, height / 2, width, height / 2, fill="#30363d")
    for i, color in ((1, X_COLOR), (2, Y_COLOR)):
        line = []
        for s in points + [None]:  # None ends the last run
            if s is None or not s[3]:  # lost: break the line
                if len(line) >= 4:
                    plot.create_line(*line, fill=color, width=2)
                line = []
                continue
            line += [px(s[0]), py(s[i] - s[i + 3])]
    plot.create_text(6, 4, anchor="nw", text=f"±{span:.0f}", fill=MUTED, font=(FONT, 8))
    plot.create_text(width - 6, 4, anchor="ne", text="x", fill=X_COLOR, font=(FONT, 9, "bold"))
    plot.create_text(width - 20, 4, anchor="ne", text="y", fill=Y_COLOR, font=(FONT, 9, "bold"))


def main():
    args = parse_args()
    # Open port, send camera settings (starts the picture stream) and orange test
    port = serial.Serial(args.port, args.baud, timeout=0)
    try:
        port.set_buffer_size(rx_size=262144, tx_size=4096)
    except (AttributeError, OSError, serial.SerialException):
        pass
    port.reset_input_buffer()
    port.write(camera_command())
    port.write(orange_command(CR_MIN, CB_MAX, Y_MIN))

    # Full screen: camera left, panel right
    root = tk.Tk()
    root.title(WINDOW)
    root.configure(bg=BG)
    root.attributes("-fullscreen", True)
    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)
    view = tk.Canvas(root, bg="black", highlightthickness=0)
    view.grid(row=0, column=0, sticky="nsew")
    panel = tk.Frame(root, bg=PANEL_BG, width=PANEL_W)
    panel.grid(row=0, column=1, sticky="ns")
    panel.pack_propagate(False)

    tk.Label(panel, text=WINDOW, bg=PANEL_BG, fg=FG, font=(FONT, 18, "bold"), anchor="w").pack(
        fill="x", padx=16, pady=(16, 0))

    heading(panel, "POSITION (half pixels)")
    readout = tk.Frame(panel, bg=PANEL_BG)
    readout.pack(fill="x", padx=16)
    values = {}
    for row, name in enumerate(("ball", "error", "status")):
        tk.Label(readout, text=name, bg=PANEL_BG, fg=MUTED, font=(FONT, 11), anchor="w", width=7).grid(
            row=row, column=0, sticky="w")
        values[name] = tk.Label(readout, text="-", bg=PANEL_BG, fg=FG, font=("Consolas", 14, "bold"), anchor="w")
        values[name].grid(row=row, column=1, sticky="w")

    heading(panel, f"ERROR, last {PLOT_MS // 1000} s")
    plot = tk.Canvas(panel, width=PANEL_W - 32, height=140, bg="#0d1117", highlightthickness=0)
    plot.pack(padx=16)

    heading(panel, "PID")
    pid_panel(panel, port)

    heading(panel, "SERVO OFFSETS")
    settings_panel(panel, port)

    tk.Label(panel, text="m mask   left click color\nF11 full screen   Esc window   q quit",
             bg=PANEL_BG, fg=MUTED, font=(FONT, 9), justify="left", anchor="w").pack(
        side="bottom", fill="x", padx=16, pady=12)

    # Log: one line per frame, x y and the time since the previous frame
    log = tk.Text(panel, height=10, bg="#0d1117", fg=FG, font=("Consolas", 10), relief="flat",
                  highlightthickness=0, state="disabled")
    log.pack(side="bottom", fill="x", padx=16)
    tk.Label(panel, text="LOG  (x y, ms between frames)", bg=PANEL_BG, fg=MUTED, font=(FONT, 10, "bold"),
             anchor="w").pack(side="bottom", fill="x", padx=16, pady=(12, 4))

    state = {"yuyv": None, "scale": 1.0, "ox": 0, "oy": 0, "click": "", "mask": True, "run": True}
    history = collections.deque(maxlen=PLOT_MS // 10)  # (ms, x2, y2, found, center_x2, center_y2)
    pictures = collections.deque(maxlen=20)  # arrival times, for pictures/s

    def to_image(event):
        """Window click -> image pixel (float), or None outside the picture."""
        if state["yuyv"] is None:
            return None
        height, width = state["yuyv"].shape[:2]
        x = (event.x - state["ox"]) / state["scale"] - 0.5
        y = (event.y - state["oy"]) / state["scale"] - 0.5
        if -0.5 <= x < width - 0.5 and -0.5 <= y < height - 0.5:
            return x, y
        return None

    def on_click(event):
        view.focus_set()  # leave the PID boxes so keys work
        spot = to_image(event)
        if spot is not None:
            x, y = round(spot[0]), round(spot[1])
            lum, cb, cr = color_at(state["yuyv"], x, y)
            state["click"] = f"({x},{y}) Y {lum:.0f} cb {cb:+.0f} cr {cr:+.0f}"
            print(state["click"])

    def on_key(event):
        if isinstance(event.widget, tk.Entry):
            return
        if event.char == "q":
            state["run"] = False
        elif event.char == "m":
            state["mask"] = not state["mask"]

    view.bind("<Button-1>", on_click)
    root.bind("<Key>", on_key)
    root.bind("<F11>", lambda _e: root.attributes("-fullscreen", not root.attributes("-fullscreen")))
    root.bind("<Escape>", lambda _e: root.attributes("-fullscreen", False))
    root.protocol("WM_DELETE_WINDOW", lambda: state.update(run=False))
    view.create_text(40, 40, anchor="nw", text="waiting for camera", fill=FG, font=(FONT, 20), tags="wait")
    image_item = view.create_image(0, 0, anchor="nw")

    buf = bytearray()
    try:
        while state["run"]:
            root.update()

            # Read USB, keep the newest picture, keep every sample
            pending = port.in_waiting
            if pending:
                buf.extend(port.read(pending))
            latest = None
            lines = []
            while True:
                got = take_frame(buf)
                if got is None:
                    break
                latest = got
                for ms, x2, y2, found in got[2]:
                    if history and ms < history[-1][0]:
                        history.clear()  # ESP32 restarted
                    dt = ms - history[-1][0] if history else 0
                    history.append((ms, x2, y2, found, CENTER_X2, CENTER_Y2))
                    lines.append(f"x {x2:4d}  y {y2:4d}  dt {dt:3d} ms" + ("" if found else "  LOST"))
            if lines:
                log.config(state="normal")
                log.insert("end", "\n".join(lines) + "\n")
                log.delete("1.0", "end-301l")  # keep the last 300 lines
                log.see("end")
                log.config(state="disabled")
            if latest is None:
                time.sleep(0.002)
                continue
            yuyv, fit, _ = latest
            state["yuyv"] = yuyv
            pictures.append(time.monotonic())

            # Picture, centered in the free space
            max_w, max_h = view.winfo_width(), view.winfo_height()
            show, scale = render(yuyv, fit, history, state["mask"], state["click"], max_w, max_h)
            state["scale"] = scale
            state["ox"], state["oy"] = (max_w - show.shape[1]) // 2, (max_h - show.shape[0]) // 2
            photo = to_photo(show)
            view.itemconfig(image_item, image=photo)
            view.coords(image_item, state["ox"], state["oy"])
            view.image = photo
            view.delete("wait")

            # Numbers and plot
            if history:
                _, x2, y2, found, tx, ty = history[-1]
                values["ball"].config(text=f"{x2:4d} {y2:4d}")
                values["error"].config(text=f"{x2 - tx:+4d} {y2 - ty:+4d}")
                span = (history[-1][0] - history[0][0]) / 1000
                rate = (len(history) - 1) / span if span > 0 else 0
            else:
                found, rate = fit["found"], 0
                values["ball"].config(text=f"{fit['x2']:4d} {fit['y2']:4d}")
            fps = (len(pictures) - 1) / (pictures[-1] - pictures[0]) if len(pictures) > 1 else 0
            values["status"].config(text=f"{'found' if found else 'LOST'}  {rate:.0f} Hz  cam {fps:.1f} fps",
                                    fg=ACCENT if found else "#f85149")
            draw_plot(plot, history)
    except tk.TclError:
        pass  # window gone
    finally:
        port.close()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == "__main__":
    main()
