"""Replay recorded receiver frames in the 3D arm visualizer."""

import argparse
import math
import struct
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

if __package__:
    from . import arm_dots
else:
    import arm_dots

MAGIC = b"\x12\xab\xcd\xef"
FRAME_FORMAT = struct.Struct("<4sBBBBI21fB3x")
FRAME_SIZE = FRAME_FORMAT.size
DEFAULT_DATA_DIR = Path(__file__).resolve().parents[1] / "test_data"


@dataclass(frozen=True)
class SensorValue:
    quaternion: tuple
    acceleration: tuple


@dataclass(frozen=True)
class ReceiverFrame:
    sequence_number: int
    side: int
    button_pressed: bool
    sensors: tuple


@dataclass
class ReplayData:
    calibrator: object
    simulation_frames: tuple
    selected_side: int
    capture_counts: dict


def decode_receiver_frame(data):
    if len(data) != FRAME_SIZE:
        raise ValueError(f"receiver frame must be {FRAME_SIZE} bytes, got {len(data)}")

    fields = FRAME_FORMAT.unpack(data)
    magic, packet_type, button, sensor_count, _reserved, sequence = fields[:6]
    if magic != MAGIC:
        raise ValueError("invalid receiver frame sync marker")
    if packet_type != 2 or sensor_count != 3:
        raise ValueError("unsupported receiver packet type or sensor count")
    if button not in (0, 1) or fields[27] not in (0, 1):
        raise ValueError("invalid button or controller-side value")

    values = fields[6:27]
    sensors = []
    for index in range(3):
        sample = values[index * 7:(index + 1) * 7]
        if not all(math.isfinite(value) for value in sample):
            raise ValueError("receiver frame contains non-finite sensor data")
        if sum(value * value for value in sample[:4]) < 1e-18:
            raise ValueError("receiver frame contains a zero quaternion")
        quaternion = arm_dots.quat_normalize(sample[:4])
        sensors.append(SensorValue(quaternion, tuple(sample[4:7])))

    return ReceiverFrame(sequence, fields[27], bool(button), tuple(sensors))


def load_capture(path):
    path = Path(path)
    data = path.read_bytes()
    if not data:
        raise ValueError(f"{path} is empty")
    if len(data) % FRAME_SIZE:
        raise ValueError(
            f"{path} has {len(data) % FRAME_SIZE} trailing bytes; "
            f"receiver frames are {FRAME_SIZE} bytes"
        )
    try:
        return tuple(
            decode_receiver_frame(data[offset:offset + FRAME_SIZE])
            for offset in range(0, len(data), FRAME_SIZE)
        )
    except ValueError as exc:
        raise ValueError(f"{path}: {exc}") from exc


def average_quaternions(quaternions):
    quaternions = tuple(quaternions)
    if not quaternions:
        raise ValueError("cannot average an empty quaternion set")
    reference = quaternions[0]
    aligned = []
    for quaternion in quaternions:
        dot = sum(a * b for a, b in zip(reference, quaternion))
        aligned.append(
            quaternion if dot >= 0 else tuple(-value for value in quaternion)
        )
    mean = tuple(
        sum(quaternion[axis] for quaternion in aligned)
        for axis in range(4)
    )
    norm = math.sqrt(sum(value * value for value in mean))
    if norm < 1e-9:
        raise ValueError("pose quaternions do not have a stable average")
    return tuple(value / norm for value in mean)


def _choose_side(captures, requested_side):
    side_counts = [Counter(frame.side for frame in frames) for frames in captures.values()]
    common_sides = set.intersection(*(set(counts) for counts in side_counts))
    if requested_side is not None:
        if requested_side not in common_sides:
            raise ValueError(f"controller side {requested_side} is missing from one or more files")
        return requested_side
    if not common_sides:
        raise ValueError("pose and simulation files do not contain a common controller side")
    totals = Counter()
    for counts in side_counts:
        totals.update(counts)
    return max(common_sides, key=totals.get)


def _average_pose(frames, side):
    selected = [frame for frame in frames if frame.side == side]
    if not selected:
        raise ValueError(f"no frames for controller side {side}")
    return [
        average_quaternions(frame.sensors[index].quaternion for frame in selected)
        for index in range(3)
    ]


def prepare_replay(down_path, sideways_path, forward_path, simulation_path, side=None):
    paths = {
        "down": Path(down_path),
        "sideways": Path(sideways_path),
        "forward": Path(forward_path),
        "simulation": Path(simulation_path),
    }
    captures = {name: load_capture(path) for name, path in paths.items()}
    selected_side = _choose_side(captures, side)

    calibrator = arm_dots.BodyCalibrator()
    calibrator.pose_down = _average_pose(captures["down"], selected_side)
    calibrator.pose_t = _average_pose(captures["sideways"], selected_side)
    calibrator.pose_fwd = _average_pose(captures["forward"], selected_side)
    if not calibrator.compute():
        raise ValueError("the three pose captures are too similar to calibrate")

    simulation_frames = tuple(
        frame for frame in captures["simulation"] if frame.side == selected_side
    )
    if not simulation_frames:
        raise ValueError(f"simulation capture has no frames for controller side {selected_side}")

    return ReplayData(
        calibrator=calibrator,
        simulation_frames=simulation_frames,
        selected_side=selected_side,
        capture_counts={name: len(frames) for name, frames in captures.items()},
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Calibrate from three binary receiver captures and visualize a simulation capture."
    )
    parser.add_argument("--down", type=Path, default=DEFAULT_DATA_DIR / "straight_down.txt")
    parser.add_argument("--sideways", type=Path, default=DEFAULT_DATA_DIR / "straight_sideways.txt")
    parser.add_argument("--forward", type=Path, default=DEFAULT_DATA_DIR / "straight_forward.txt")
    parser.add_argument("--simulation", type=Path, default=DEFAULT_DATA_DIR / "simulated_received.txt")
    parser.add_argument("--side", type=int, choices=(0, 1), help="Controller side (auto-selects the common side by default)")
    parser.add_argument("--fps", type=float, default=50.0, help="Replay rate (default: 50 frames per second)")
    parser.add_argument("--once", action="store_true", help="Stop at the end instead of looping")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.fps <= 0:
        raise SystemExit("--fps must be greater than zero")

    try:
        replay = prepare_replay(
            args.down, args.sideways, args.forward, args.simulation, args.side
        )
    except (OSError, ValueError) as exc:
        raise SystemExit(f"Cannot prepare replay: {exc}") from exc

    print(f"Selected controller side: {replay.selected_side}")
    for name, count in replay.capture_counts.items():
        print(f"  {name}: {count} receiver frames")
    print(f"Pose calibration succeeded; replaying {len(replay.simulation_frames)} simulation frames.")

    if arm_dots.tk is None:
        raise SystemExit("Tkinter is required to visualize playback.")

    root = arm_dots.tk.Tk()
    app = arm_dots.ArmDotsApp(root)
    root.title("Recorded Receiver Playback")
    app.calibrator = replay.calibrator
    app.cal_step = 4
    app._update_cal_banner()
    app.port_box.configure(state="disabled")
    app.conn_btn.configure(state="disabled")
    app.sim_button.configure(state="disabled")
    app.status_lbl.configure(
        text=f"Replaying side {replay.selected_side} · {len(replay.simulation_frames)} frames"
    )

    index = 0
    delay_ms = max(1, round(1000.0 / args.fps))

    def replay_next():
        nonlocal index
        frame = replay.simulation_frames[index]
        with app.lock:
            app.quats = [sensor.quaternion for sensor in frame.sensors]
            app.packets += 1
        index += 1
        if index == len(replay.simulation_frames):
            if args.once:
                app.status_lbl.configure(text="Playback complete")
                return
            index = 0
        root.after(delay_ms, replay_next)

    root.after(0, replay_next)
    root.mainloop()


if __name__ == "__main__":
    main()
