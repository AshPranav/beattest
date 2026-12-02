"""
Simple Line-and-Dot 3D Arm Visualizer (World-Frame Quaternions + Button Calibration)
=====================================================================================
Reads 3 IMU quaternions + button state from ESP32-C3 serial:
    S0,Q,w,x,y,z,A,ax,ay,az | S1,Q,w,x,y,z,A,ax,ay,az | S2,Q,w,x,y,z,A,ax,ay,az
    BUTTON,PRESSED

Push-button workflow:
    Press 1 -> Capture Pose 1: Straight Downwards
    Press 2 -> Capture Pose 2: T-Pose (Arm Right)
    Press 3 -> Capture Pose 3: Straight Forwards -> Calibrated!
    Press 4 -> Restart calibration from Pose 1

Usage:
    python3 tools/arm_dots.py
"""

import math
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


# ==============================================================================
#  SENSOR-TO-ARM MAPPING (verify against your physical wiring!)
#    S0 = BMI160 #1 (SPI CS GPIO 10)
#    S1 = BMI160 #2 (SPI CS GPIO 3)
#    S2 = MPU6050   (I2C SDA GPIO 8, SCL GPIO 9)
# ==============================================================================
SENSOR_MAP = {
    "bicep": 0,
    "forearm": 1,
    "wrist": 2,
}

BONE_LOCAL_AXIS = (0.0, -1.0, 0.0)


# ==============================================================================
#  QUATERNION, MATRIX & VECTOR MATH
# ==============================================================================

def vec_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vec_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def vec_norm(v):
    n = math.sqrt(vec_dot(v, v))
    if n < 1e-9:
        return (0.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vec_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vec_scale(v, s):
    return (v[0] * s, v[1] * s, v[2] * s)


def vec_len(v):
    return math.sqrt(vec_dot(v, v))


def angle_between_deg(a, b):
    la, lb = vec_len(a), vec_len(b)
    if la < 1e-9 or lb < 1e-9:
        return 0.0
    cos_t = max(-1.0, min(1.0, vec_dot(a, b) / (la * lb)))
    return math.degrees(math.acos(cos_t))


def quat_normalize(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / n, x / n, y / n, z / n)


def quat_to_mat3(q):
    w, x, y, z = quat_normalize(q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)),
        (2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)),
    )


def mat3_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def mat3_T(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def mat3_vec(m, v):
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def rotation_axis_from_mat3(m):
    ax = (m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
    return vec_norm(ax)


# ==============================================================================
#  3-POSE BODY-FRAME CALIBRATOR
# ==============================================================================

class BodyCalibrator:
    """Aligns each sensor's world quaternion to Body Frame (+X Right, +Y Up, +Z Forward)."""

    def __init__(self):
        self.pose_down = [None, None, None]
        self.pose_t = [None, None, None]
        self.pose_fwd = [None, None, None]
        self.r_body_from_world = [None, None, None]
        self.r_mount = [None, None, None]
        self.calibrated = False

    def reset(self):
        self.pose_down = [None, None, None]
        self.pose_t = [None, None, None]
        self.pose_fwd = [None, None, None]
        self.r_body_from_world = [None, None, None]
        self.r_mount = [None, None, None]
        self.calibrated = False

    def compute(self):
        for i in range(3):
            if self.pose_down[i] is None or self.pose_t[i] is None or self.pose_fwd[i] is None:
                return False

            r_down = quat_to_mat3(self.pose_down[i])
            r_t = quat_to_mat3(self.pose_t[i])
            r_fwd = quat_to_mat3(self.pose_fwd[i])

            r_down_to_t = mat3_mul(r_t, mat3_T(r_down))
            r_down_to_fwd = mat3_mul(r_fwd, mat3_T(r_down))

            z_world = rotation_axis_from_mat3(r_down_to_t)
            left_world = rotation_axis_from_mat3(r_down_to_fwd)
            x_raw = (-left_world[0], -left_world[1], -left_world[2])

            z_axis = vec_norm(z_world)
            x_ortho = vec_sub(x_raw, vec_scale(z_axis, vec_dot(x_raw, z_axis)))
            x_axis = vec_norm(x_ortho)
            y_axis = vec_norm(vec_cross(z_axis, x_axis))

            if vec_dot(z_axis, z_axis) < 0.5 or vec_dot(x_axis, x_axis) < 0.5:
                return False

            r_world_from_body = (
                (x_axis[0], y_axis[0], z_axis[0]),
                (x_axis[1], y_axis[1], z_axis[1]),
                (x_axis[2], y_axis[2], z_axis[2]),
            )
            self.r_body_from_world[i] = mat3_T(r_world_from_body)
            self.r_mount[i] = mat3_mul(mat3_T(r_down), r_world_from_body)

        self.calibrated = True
        return True

    def body_bone_dir(self, sensor_idx, raw_q):
        """Return the segment's direction vector in body/world space."""
        r_raw = quat_to_mat3(raw_q)
        if not self.calibrated or self.r_mount[sensor_idx] is None:
            return mat3_vec(r_raw, BONE_LOCAL_AXIS)
        r_body = mat3_mul(
            self.r_body_from_world[sensor_idx],
            mat3_mul(r_raw, self.r_mount[sensor_idx]),
        )
        return mat3_vec(r_body, BONE_LOCAL_AXIS)


# ==============================================================================
#  SERIAL PARSER
# ==============================================================================

def parse_serial_line(line):
    """Returns (dict_of_quats, event_str_or_None)."""
    s = line.strip()
    if s == "BUTTON,PRESSED":
        return {}, "BUTTON"
    if s.startswith("CAL_START"):
        return {}, "CAL_START"
    if s == "CAL_DONE":
        return {}, "CAL_DONE"
    if s == "CAL_FAIL":
        return {}, "CAL_FAIL"

    parsed = {}
    for chunk in line.split("|"):
        parts = [p.strip() for p in chunk.strip().split(",")]
        if len(parts) >= 6 and parts[0].startswith("S") and parts[1] == "Q":
            try:
                idx = int(parts[0][1:])
                q = (float(parts[2]), float(parts[3]), float(parts[4]), float(parts[5]))
                if 0 <= idx <= 2:
                    parsed[idx] = quat_normalize(q)
            except ValueError:
                continue
    return parsed, None


# ==============================================================================
#  LINE-AND-DOT GUI WITH PUSH-BUTTON CALIBRATION
# ==============================================================================

class ArmDotsApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Arm Line & Dot Visualizer (Button-Triggered Calibration)")
        self.root.geometry("950x680")
        self.root.configure(bg="#111318")

        self.lock = threading.Lock()
        self.quats = [(1.0, 0.0, 0.0, 0.0)] * 3
        self.packets = 0
        self.last_btn_seen_at = 0.0
        self.last_btn_trigger_at = 0.0
        self.btn_is_down = False
        self.pending_trigger = False

        self.calibrator = BodyCalibrator()
        self.cal_step = 0  # 0=ready, -1=hold_still_3s, 1=need_down, 2=need_t, 3=need_fwd, 4=calibrated
        self.hold_still_until = 0.0
        self.pending_event = None

        self.serial_stop = threading.Event()
        self.serial_thread = None

        self.cam_yaw = 0.0
        self.cam_pitch = -0.12
        self._drag_last = None

        self._build_ui()
        self._refresh_ports()
        self._update_cal_banner()
        self._tick()

    def _build_ui(self):
        top = tk.Frame(self.root, bg="#181b22", padx=10, pady=8)
        top.pack(fill="x")

        tk.Label(top, text="Port:", bg="#181b22", fg="#e2e8f0").pack(side="left")
        self.port_var = tk.StringVar(value="/dev/ttyACM0")
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=16)
        self.port_box.pack(side="left", padx=6)

        tk.Button(top, text="Scan", command=self._refresh_ports, bg="#2d3342", fg="white", relief="flat").pack(side="left", padx=2)
        self.conn_btn = tk.Button(top, text="Connect", command=self._toggle_serial, bg="#16a34a", fg="white", relief="flat", width=10)
        self.conn_btn.pack(side="left", padx=6)

        self.status_lbl = tk.Label(top, text="Disconnected", bg="#181b22", fg="#94a3b8")
        self.status_lbl.pack(side="left", padx=8)

        tk.Button(top, text="Sim Button Press", command=self._trigger_calibration_step, bg="#2563eb", fg="white", relief="flat").pack(side="right", padx=4)
        self.bend_lbl = tk.Label(top, text="Arm: --", bg="#181b22", fg="#38bdf8", font=("Segoe UI", 11, "bold"))
        self.bend_lbl.pack(side="right", padx=10)

        # Calibration prompt banner
        self.cal_banner = tk.Label(
            self.root, text="", bg="#1e293b", fg="#fbbf24",
            font=("Segoe UI", 11, "bold"), pady=8
        )
        self.cal_banner.pack(fill="x")

        self.canvas = tk.Canvas(self.root, bg="#0d0f14", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<ButtonPress-1>", self._drag_start)
        self.canvas.bind("<B1-Motion>", self._drag_move)

        self.info_lbl = tk.Label(self.root, text="", bg="#181b22", fg="#cbd5e1", font=("Consolas", 9), anchor="w", padx=10, pady=6)
        self.info_lbl.pack(fill="x")

    def _refresh_ports(self):
        ports = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0"]
        if HAS_SERIAL:
            for p in serial.tools.list_ports.comports():
                if p.device not in ports:
                    ports.insert(0, p.device)
        self.port_box["values"] = ports

    def _toggle_serial(self):
        if self.serial_thread and self.serial_thread.is_alive():
            self.serial_stop.set()
            self.conn_btn.configure(text="Connect", bg="#16a34a")
            self.status_lbl.configure(text="Disconnected", fg="#94a3b8")
            return
        if not HAS_SERIAL:
            self.status_lbl.configure(text="Install pyserial: pip install pyserial", fg="#f87171")
            return
        self.serial_stop.clear()
        port = self.port_var.get().strip()
        self.serial_thread = threading.Thread(target=self._serial_worker, args=(port,), daemon=True)
        self.serial_thread.start()
        self.conn_btn.configure(text="Disconnect", bg="#dc2626")
        self.status_lbl.configure(text=f"Connecting {port}...", fg="#fbbf24")

    def _serial_worker(self, port):
        try:
            with serial.Serial(port, 115200, timeout=0.5) as ser:
                self.root.after(0, lambda: self.status_lbl.configure(text=f"Connected: {port}", fg="#4ade80"))
                while not self.serial_stop.is_set():
                    line = ser.readline().decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue
                    parsed, ev = parse_serial_line(line)
                    now = time.monotonic()
                    with self.lock:
                        if ev == "CAL_START":
                            self.pending_event = "CAL_START"
                        elif ev == "CAL_DONE":
                            self.pending_event = "CAL_DONE"
                        elif ev == "CAL_FAIL":
                            self.pending_event = "CAL_FAIL"
                        elif ev == "BUTTON":
                            self.last_btn_seen_at = now
                            # Rising-edge + 450 ms debounce so holding the button triggers once
                            if not self.btn_is_down and (now - self.last_btn_trigger_at) > 0.45:
                                self.btn_is_down = True
                                self.last_btn_trigger_at = now
                                self.pending_trigger = True
                        elif parsed:
                            for idx, q in parsed.items():
                                self.quats[idx] = q
                            self.packets += 1
                            if self.btn_is_down and (now - self.last_btn_seen_at) > 0.15:
                                self.btn_is_down = False
        except Exception as exc:
            self.root.after(0, lambda e=str(exc): self.status_lbl.configure(text=f"Error: {e}", fg="#f87171"))
            self.root.after(0, lambda: self.conn_btn.configure(text="Connect", bg="#16a34a"))

    def _trigger_calibration_step(self):
        with self.lock:
            qs = list(self.quats)

        if self.cal_step == 0 or self.cal_step == 4:
            # Start (or restart) calibration -> capture Pose 1 immediately on first press,
            # or enter Pose 1 waiting state? Wait: if user presses button to START calibration,
            # step 0 -> prompt Pose 1 (Down), then next press captures Down, etc.
            self.calibrator.reset()
            self.cal_step = 1
        elif self.cal_step == 1:
            self.calibrator.pose_down = list(qs)
            self.cal_step = 2
        elif self.cal_step == 2:
            self.calibrator.pose_t = list(qs)
            self.cal_step = 3
        elif self.cal_step == 3:
            self.calibrator.pose_fwd = list(qs)
            if self.calibrator.compute():
                self.cal_step = 4
            else:
                self.calibrator.reset()
                self.cal_step = 1
                self.cal_banner.configure(
                    text="Poses too similar! Hold STRAIGHT DOWNWARDS and press button to retry.",
                    bg="#7f1d1d", fg="#fecaca"
                )
                return

        self._update_cal_banner()

    def _update_cal_banner(self):
        if self.cal_step == -1:
            rem = max(0.0, self.hold_still_until - time.monotonic())
            self.cal_banner.configure(
                text=f"HOLD ALL SENSORS STILL... {rem:.1f}s (Calibrating gyro offsets)",
                bg="#7c2d12", fg="#fed7aa"
            )
            return

        msgs = {
            0: ("Press the push button to start 3s gyro calibration (hold still).", "#1e293b", "#94a3b8"),
            1: ("STEP 1/3: Hold arm STRAIGHT DOWNWARDS, then press the button.", "#1e3a8a", "#93c5fd"),
            2: ("STEP 2/3: Hold arm in T-POSE (straight right), then press the button.", "#064e3b", "#6ee7b7"),
            3: ("STEP 3/3: Hold arm STRAIGHT FORWARDS, then press the button.", "#78350f", "#fde68a"),
            4: ("CALIBRATED (Body Axes active). Press the button anytime to recalibrate.", "#14532d", "#86efac"),
        }
        text, bg, fg = msgs[self.cal_step]
        self.cal_banner.configure(text=text, bg=bg, fg=fg)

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

    def _tick(self):
        trigger_now = False
        ev_now = None
        with self.lock:
            qs = list(self.quats)
            pkts = self.packets
            if self.pending_trigger:
                self.pending_trigger = False
                trigger_now = True
            if self.pending_event:
                ev_now = self.pending_event
                self.pending_event = None

        if ev_now == "CAL_START":
            self.calibrator.reset()
            self.cal_step = -1
            self.hold_still_until = time.monotonic() + 3.0
            self._update_cal_banner()
        elif ev_now == "CAL_DONE":
            self.cal_step = 1
            self._update_cal_banner()
        elif ev_now == "CAL_FAIL":
            self.cal_step = 0
            self.cal_banner.configure(
                text="Gyro calibration failed! Press button to retry.",
                bg="#7f1d1d", fg="#fecaca"
            )
        elif trigger_now and self.cal_step != -1:
            self._trigger_calibration_step()

        if self.cal_step == -1:
            self._update_cal_banner()

        v_bicep = self.calibrator.body_bone_dir(SENSOR_MAP["bicep"], qs[SENSOR_MAP["bicep"]])
        v_fore = self.calibrator.body_bone_dir(SENSOR_MAP["forearm"], qs[SENSOR_MAP["forearm"]])
        v_wrist = self.calibrator.body_bone_dir(SENSOR_MAP["wrist"], qs[SENSOR_MAP["wrist"]])

        shoulder = (0.35, 0.2, 0.0)
        elbow = vec_add(shoulder, vec_scale(v_bicep, 1.3))
        wrist = vec_add(elbow, vec_scale(v_fore, 1.2))
        hand = vec_add(wrist, vec_scale(v_wrist, 0.6))

        bend_deg = angle_between_deg(v_bicep, v_fore)
        state = "STRAIGHT" if bend_deg < 20.0 else f"BENT ({bend_deg:.0f} deg)"
        self.bend_lbl.configure(
            text=f"Arm: {state}",
            fg="#4ade80" if bend_deg < 20.0 else "#fbbf24"
        )

        c = self.canvas
        c.delete("all")
        w = max(c.winfo_width(), 200)
        h = max(c.winfo_height(), 200)

        for g in range(-2, 3):
            a = self._project((g, -2.2, -2), w, h)
            b = self._project((g, -2.2, 2), w, h)
            c.create_line(a[0], a[1], b[0], b[1], fill="#1e2430")
            a2 = self._project((-2, -2.2, g), w, h)
            b2 = self._project((2, -2.2, g), w, h)
            c.create_line(a2[0], a2[1], b2[0], b2[1], fill="#1e2430")

        p_sh = self._project(shoulder, w, h)
        p_el = self._project(elbow, w, h)
        p_wr = self._project(wrist, w, h)
        p_hd = self._project(hand, w, h)

        c.create_line(p_sh[0], p_sh[1], p_el[0], p_el[1], fill="#38bdf8", width=4)
        c.create_line(p_el[0], p_el[1], p_wr[0], p_wr[1], fill="#a78bfa", width=4)
        c.create_line(p_wr[0], p_wr[1], p_hd[0], p_hd[1], fill="#f472b6", width=3)

        # Dots (radius scales with depth so pointing into the screen is obvious)
        for pt, color, name in [
            (p_sh, "#ffffff", "Shoulder"),
            (p_el, "#38bdf8", "Elbow"),
            (p_wr, "#a78bfa", "Wrist"),
            (p_hd, "#f472b6", "Hand"),
        ]:
            r = max(3, min(11, int(28.0 / pt[2])))
            c.create_oval(pt[0] - r, pt[1] - r, pt[0] + r, pt[1] + r, fill=color, outline="#0d0f14", width=2)
            c.create_text(pt[0] + r + 5, pt[1], text=name, fill=color, anchor="w", font=("Segoe UI", 9))

        self.info_lbl.configure(
            text=f"Pkts: {pkts} | Bicep(S{SENSOR_MAP['bicep']}): {qs[SENSOR_MAP['bicep']]} | Forearm(S{SENSOR_MAP['forearm']}): {qs[SENSOR_MAP['forearm']]} | Wrist(S{SENSOR_MAP['wrist']}): {qs[SENSOR_MAP['wrist']]}"
        )
        self.root.after(33, self._tick)


if __name__ == "__main__":
    root = tk.Tk()
    ArmDotsApp(root)
    root.mainloop()
