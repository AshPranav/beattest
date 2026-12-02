"""
Fake IMU Sensor Simulator
=========================
Generates realistic arm-swinging quaternion data and sends it
over UDP — exactly like send_blender.py would from real sensors.

No hardware needed. Run this alongside visualizer.py to see the arm move.

Usage:
    python fake_imu.py              # auto-animate mode (default)
    python fake_imu.py --swing      # exaggerated Beat Saber swing
"""

import socket
import json
import math
import time
import sys

# ─── Config ───────────────────────────────────────────────
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005
FPS = 50               # Same rate as the real ESP32 (20ms loop)
DT = 1.0 / FPS

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


# ─── Quaternion Math ──────────────────────────────────────

def quat_from_axis_angle(ax, ay, az, angle_rad):
    """
    Create a quaternion [w, x, y, z] from:
      - an axis (ax, ay, az)   — which direction to rotate around
      - an angle in radians    — how far to rotate

    Formula:
      w = cos(angle/2)
      x = ax * sin(angle/2)
      y = ay * sin(angle/2)
      z = az * sin(angle/2)
    """
    half = angle_rad * 0.5
    s = math.sin(half)
    return [math.cos(half), ax * s, ay * s, az * s]


def quat_multiply(a, b):
    """
    Hamilton product: combines two rotations into one.

    If 'a' rotates you to orientation A, and 'b' rotates from A to B,
    then quat_multiply(a, b) rotates you directly to B.
    """
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ]


def quat_normalize(q):
    """Keep quaternion at unit length (required for valid rotation)."""
    n = math.sqrt(sum(c * c for c in q))
    if n < 1e-10:
        return [1.0, 0.0, 0.0, 0.0]
    return [c / n for c in q]


# ─── Motion Patterns ─────────────────────────────────────

def gentle_motion(t):
    """Calm, slow arm movement — good for testing."""

    # Shoulder: swing forward/back around X axis
    pitch = math.sin(t * 1.2) * 0.7            # ±40 degrees
    twist = math.sin(t * 0.5) * 0.25           # slight Y twist
    roll  = math.sin(t * 0.8 + 1.0) * 0.15     # slight Z roll

    q_pitch = quat_from_axis_angle(1, 0, 0, pitch)
    q_twist = quat_from_axis_angle(0, 1, 0, twist)
    q_roll  = quat_from_axis_angle(0, 0, 1, roll)

    q_upper = quat_multiply(quat_multiply(q_pitch, q_twist), q_roll)
    q_upper = quat_normalize(q_upper)

    # Elbow: bend in and out (always bends in -X direction)
    bend = (math.sin(t * 1.8) * 0.5 + 0.5) * -1.2   # 0 to -69 degrees
    q_elbow = quat_from_axis_angle(1, 0, 0, bend)

    # Forearm absolute = upper arm rotation × elbow bend
    q_forearm = quat_multiply(q_upper, q_elbow)
    q_forearm = quat_normalize(q_forearm)

    return q_upper, q_forearm


def beat_saber_swing(t):
    """Exaggerated slash motion — like swinging a saber."""

    # Fast aggressive shoulder swing
    pitch = math.sin(t * 3.0) * 1.3             # ±75 degrees, fast
    twist = math.sin(t * 1.5 + 0.5) * 0.6       # strong twist
    roll  = math.cos(t * 2.2) * 0.4             # noticeable roll

    q_pitch = quat_from_axis_angle(1, 0, 0, pitch)
    q_twist = quat_from_axis_angle(0, 1, 0, twist)
    q_roll  = quat_from_axis_angle(0, 0, 1, roll)

    q_upper = quat_multiply(quat_multiply(q_pitch, q_twist), q_roll)
    q_upper = quat_normalize(q_upper)

    # Snappy elbow — extends on downswing, bends on upswing
    bend = (math.sin(t * 3.0 + 1.0) * 0.5 + 0.5) * -1.8  # deeper bend
    q_elbow = quat_from_axis_angle(1, 0, 0, bend)

    q_forearm = quat_multiply(q_upper, q_elbow)
    q_forearm = quat_normalize(q_forearm)

    return q_upper, q_forearm


# ─── Main Loop ────────────────────────────────────────────

def main():
    mode = "swing" if "--swing" in sys.argv else "gentle"
    motion_fn = beat_saber_swing if mode == "swing" else gentle_motion

    print(f"Fake IMU Simulator")
    print(f"  Mode:   {mode}")
    print(f"  Target: {UDP_HOST}:{UDP_PORT}")
    print(f"  Rate:   {FPS} Hz")
    print(f"\nSending... (Ctrl+C to stop)\n")

    t = 0.0

    try:
        while True:
            t += DT

            q_upper, q_forearm = motion_fn(t)

            # Send both bones — same format as send_blender.py
            for bone, q in [("Bone", q_upper), ("Bone.001", q_forearm)]:
                packet = json.dumps({"bone": bone, "q": q})
                sock.sendto(packet.encode(), (UDP_HOST, UDP_PORT))

            time.sleep(DT)

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
