"""
Fake IMU Sensor Simulator
=========================
Generates arm-swinging quaternion data. By default it sends Blender-compatible
UDP packets; --record writes receiver-compatible binary frames for driver tests.

Usage:
    python fake_imu.py              # auto-animate mode (default)
    python fake_imu.py --swing      # exaggerated Beat Saber swing
    python fake_imu.py --record test_data/simulated.txt
"""

import argparse
import json
import math
import socket
import struct
import time
from pathlib import Path

# ─── Config ───────────────────────────────────────────────
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005
FPS = 50               # Same rate as the real ESP32 (20ms loop)
DT = 1.0 / FPS
RECEIVER_MAGIC = b"\x12\xab\xcd\xef"
RECEIVER_FRAME = struct.Struct("<4sBBBBI21fB3x")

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


def simulated_receiver_frame(sequence, q_upper, q_forearm, t):
    """Pack one fake sample in the receiver's 100-byte USB wire format."""
    wrist_flex = math.sin(t * 2.4) * 0.25
    q_wrist = quat_normalize(quat_multiply(
        q_forearm, quat_from_axis_angle(0, 0, 1, wrist_flex)
    ))
    quaternions = (q_upper, q_forearm, q_wrist)

    sensor_values = []
    for index in range(3):
        phase = t * 1.7 + index * 0.6
        acceleration = (
            1.5 * math.sin(phase),
            0.8 * math.cos(phase * 0.8),
            0.5 * math.sin(phase * 0.5),
        )
        sensor_values.extend(quaternions[index])
        sensor_values.extend(acceleration)

    return RECEIVER_FRAME.pack(
        RECEIVER_MAGIC,
        2,  # PACKET_TYPE_MULTI_SENSOR
        0,  # button not pressed
        3,  # sensor count
        0,  # reserved
        sequence,
        *sensor_values,
        0,  # right-controller side, matching receiver.c
    )


# ─── Main Loop ────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="Generate fake IMU data.")
    parser.add_argument("--swing", action="store_true", help="Use exaggerated swing motion")
    parser.add_argument("--record", type=Path, help="Write receiver-format binary frames to this file")
    parser.add_argument("--seconds", type=float, default=10.0, help="Duration of --record output (default: 10)")
    args = parser.parse_args()

    mode = "swing" if args.swing else "gentle"
    motion_fn = beat_saber_swing if args.swing else gentle_motion

    print(f"Fake IMU Simulator")
    print(f"  Mode:   {mode}")
    print(f"  Rate:   {FPS} Hz")

    if args.record:
        if args.seconds <= 0:
            parser.error("--seconds must be greater than zero")
        args.record.parent.mkdir(parents=True, exist_ok=True)
        frame_count = max(1, round(args.seconds * FPS))
        try:
            with args.record.open("xb") as capture:
                for sequence in range(frame_count):
                    t = (sequence + 1) * DT
                    q_upper, q_forearm = motion_fn(t)
                    capture.write(simulated_receiver_frame(
                        sequence, q_upper, q_forearm, t
                    ))
        except FileExistsError:
            parser.error(f"{args.record} already exists; remove it or choose another path")
        print(f"Wrote {frame_count} frames ({frame_count * RECEIVER_FRAME.size} bytes) to {args.record}")
        return

    print(f"  Target: {UDP_HOST}:{UDP_PORT}")
    print("\nSending... (Ctrl+C to stop)\n")
    t = 0.0

    try:
        while True:
            t += DT

            q_upper, q_forearm = motion_fn(t)

            # Keep the existing Blender-compatible UDP behavior.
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
