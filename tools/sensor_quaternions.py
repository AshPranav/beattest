"""Display live ESP32-C3 sensor quaternions in a separate window."""

import math
import tkinter as tk
from tkinter import ttk

from arm_dots import HAS_SERIAL, SENSOR_MAP, parse_serial_line, quat_normalize, quat_to_mat3

if HAS_SERIAL:
    import serial
    from serial.tools import list_ports


def relative_quaternion(reference, current):
    """Express the current orientation in the reference pose's axes."""
    rw, rx, ry, rz = reference
    w, x, y, z = current
    return quat_normalize((
        rw * w + rx * x + ry * y + rz * z,
        rw * x - rx * w - ry * z + rz * y,
        rw * y + rx * z - ry * w - rz * x,
        rw * z - rx * y + ry * x - rz * w,
    ))


def axis_deviation_percent(quat):
    """Return magnitudes of the shortest rotation vector, scaled by 180°."""
    w, x, y, z = quat
    length = math.hypot(x, y, z)
    if length == 0:
        return (0.0, 0.0, 0.0)
    scale = 200 * math.atan2(length, abs(w)) / math.pi
    return tuple(scale * abs(component) / length for component in (x, y, z))


class SensorQuaternionsApp:
    def __init__(self, root):
        self.root = root
        root.title("Sensor Quaternions")
        root.geometry("900x360")
        root.minsize(670, 290)
        root.configure(bg="#181b22")
        root.protocol("WM_DELETE_WINDOW", self._close)

        self.connection = None
        self.buffer = b""
        self.quats = {}
        self.zero_refs = {}
        self.cam_yaw = 0.48
        self.cam_pitch = -0.30
        self._drag_last = None

        controls = ttk.Frame(root, padding=10)
        controls.pack(fill="x")
        ttk.Label(controls, text="Serial port").pack(side="left")
        self.port = ttk.Combobox(controls, width=18)
        self.port.pack(side="left", padx=6)
        ttk.Button(controls, text="Scan", command=self._refresh_ports).pack(side="left")
        self.connect = ttk.Button(controls, text="Connect", command=self._toggle_serial)
        self.connect.pack(side="left", padx=6)
        self.status = ttk.Label(controls, text="Disconnected")
        self.status.pack(side="left")
        self.zero = ttk.Button(controls, text="Zero all", command=self._zero_all, state="disabled")
        self.zero.pack(side="left", padx=6)
        ttk.Label(controls, text="Drag an axis view to orbit").pack(side="right")
        self._refresh_ports()

        ttk.Label(root, text="Axis deviation from zero (180° = 100%)", padding=(10, 4)).pack()
        sensors = tk.Frame(self.root, bg="#181b22", padx=6, pady=6)
        sensors.pack(fill="both", expand=True)
        sensors.rowconfigure(0, weight=1)
        self.sensor_views = {}
        for segment, idx in sorted(SENSOR_MAP.items(), key=lambda item: item[1]):
            sensors.columnconfigure(idx, weight=1, uniform="sensor")
            panel = tk.Frame(sensors, bg="#202531")
            panel.grid(row=0, column=idx, sticky="nsew", padx=4)
            tk.Label(
                panel, text=f"S{idx} · {segment.title()}", bg="#202531", fg="#e2e8f0",
                font=("TkDefaultFont", 10, "bold"), pady=4,
            ).pack()
            view = tk.Canvas(panel, width=1, height=120, bg="#202531", highlightthickness=0)
            view.pack(fill="both", expand=True)
            view.bind("<ButtonPress-1>", self._drag_start)
            view.bind("<B1-Motion>", self._drag_move)
            values = tk.Label(panel, bg="#202531", fg="#cbd5e1", font="TkFixedFont", pady=5)
            values.pack(fill="x")
            self.sensor_views[idx] = (view, values)
        self._tick()

    def _refresh_ports(self):
        ports = [port.device for port in list_ports.comports()] if HAS_SERIAL else []
        self.port["values"] = ports
        if not self.port.get():
            self.port.set(ports[0] if ports else "/dev/ttyACM0")

    def _toggle_serial(self):
        if self.connection is not None:
            self._disconnect()
            return
        if not HAS_SERIAL:
            self.status.configure(text="Install pyserial: pip install pyserial")
            return
        try:
            self.connection = serial.Serial(self.port.get().strip(), 115200, timeout=0)
        except (serial.SerialException, ValueError) as exc:
            self.status.configure(text=str(exc))
            return
        self.quats.clear()
        self.buffer = b""
        self.connect.configure(text="Disconnect")
        self.status.configure(text="Waiting for sensor data")

    def _disconnect(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        self.connect.configure(text="Connect")
        self.status.configure(text="Disconnected")
        self.quats.clear()
        self.zero_refs.clear()
        self.zero.configure(state="disabled")

    def _close(self):
        self._disconnect()
        self.root.destroy()

    def _tick(self):
        if self.connection is not None:
            try:
                data = self.connection.read(8192)
            except serial.SerialException as exc:
                self._disconnect()
                self.status.configure(text=str(exc))
            else:
                if data:
                    self._receive(data)

        for idx in self.sensor_views:
            self._draw_sensor(idx, self.quats.get(idx))
        self.root.after(33, self._tick)

    def _receive(self, data):
        *lines, self.buffer = (self.buffer + data).split(b"\n")
        if len(self.buffer) > 4096:
            self.buffer = b""
        for line in lines:
            parsed, _ = parse_serial_line(line.decode("utf-8", errors="replace"))
            self.quats.update({idx: q for idx, q in parsed.items() if all(map(math.isfinite, q))})
        if self.quats:
            self.zero.configure(state="normal")
            self.status.configure(text="Connected · Zero set" if self.zero_refs else "Connected")

    def _zero_all(self):
        self.zero_refs = self.quats.copy()
        for idx in self.sensor_views:
            self._draw_sensor(idx, self.quats.get(idx))
        self.status.configure(text="Connected · Zero set")

    def _drag_start(self, event):
        self._drag_last = (event.x, event.y)

    def _drag_move(self, event):
        if self._drag_last is None:
            return
        dx = event.x - self._drag_last[0]
        dy = event.y - self._drag_last[1]
        self.cam_yaw += dx * 0.008
        self.cam_pitch = max(-1.3, min(1.3, self.cam_pitch + dy * 0.008))
        self._drag_last = (event.x, event.y)

    def _project(self, p, w, h):
        """First-person projection: +X=Right, +Y=Up, +Z=Forward (into screen)."""
        cy, sy = math.cos(self.cam_yaw), math.sin(self.cam_yaw)
        cp, sp = math.cos(self.cam_pitch), math.sin(self.cam_pitch)
        x1 = p[0] * cy - p[2] * sy
        z1 = p[0] * sy + p[2] * cy
        y2 = p[1] * cp - z1 * sp
        z2 = p[1] * sp + z1 * cp
        dist = max(0.5, 3.8 + z2)
        scale = min(w, h) * 0.7 / dist
        return (w * 0.5 + x1 * scale, h * 0.45 - y2 * scale, dist)

    def _draw_sensor(self, idx, quat):
        view, values = self.sensor_views[idx]
        view.delete("all")
        width, height = view.winfo_width(), view.winfo_height()
        if quat is None:
            view.create_text(width / 2, height / 2, text="Waiting for data", fill="#94a3b8")
            values.configure(text="w      —   x      —\ny      —   z      —\n\nX —   Y —   Z —")
            return

        if idx in self.zero_refs:
            quat = relative_quaternion(self.zero_refs[idx], quat)
            if quat[0] < 0:
                quat = tuple(-component for component in quat)
        w, x, y, z = quat
        dx, dy, dz = axis_deviation_percent(quat)
        values.configure(text=(
            f"w {w:+.6f}   x {x:+.6f}\ny {y:+.6f}   z {z:+.6f}\n\n"
            f"X {dx:.1f}%  Y {dy:.1f}%  Z {dz:.1f}%"
        ))
        rotation = quat_to_mat3(quat)
        origin_x, origin_y, _ = self._project((0, 0, 0), width, height)
        axes = []
        for column, (label, color) in enumerate((("X", "#f87171"), ("Y", "#4ade80"), ("Z", "#60a5fa"))):
            axis = tuple(1.45 * row[column] for row in rotation)
            end_x, end_y, depth = self._project(axis, width, height)
            axes.append((depth, end_x, end_y, label, color))

        for _, end_x, end_y, label, color in sorted(axes, reverse=True):
            view.create_line(origin_x, origin_y, end_x, end_y, arrow=tk.LAST, width=2, fill=color)
            view.create_text(end_x + 7, end_y - 6, text=label, fill=color, font=("TkDefaultFont", 9, "bold"))
        view.create_oval(origin_x - 2, origin_y - 2, origin_x + 2, origin_y + 2, fill="#e2e8f0", outline="")


if __name__ == "__main__":
    root = tk.Tk()
    SensorQuaternionsApp(root)
    root.mainloop()
