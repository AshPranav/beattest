"""Record receiver USB frames as a compact binary test file."""

import argparse
from pathlib import Path

MAGIC = b"\x12\xab\xcd\xef"
FRAME_SIZE = 100
DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[1] / "test_data"
POSES = ("straight_down", "straight_forward", "straight_sideways")
OUTPUT_NAMES = {
    "straight_down": "straight_down.txt",
    "straight_forward": "straight_forward.txt",
    "straight_sideways": "straight_sideways.txt",
    "simulated": "simulated_received.txt",
}
CAPTURE_TYPES = (*POSES, "simulated")


class FrameDecoder:
    """Extract complete receiver frames from arbitrary serial read chunks."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []

        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                del self.buffer[:-len(MAGIC) + 1]
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break

            frame = bytes(self.buffer[:FRAME_SIZE])
            if frame[4] != 2 or frame[6] != 3 or frame[96] not in (0, 1):
                del self.buffer[0]
                continue

            frames.append(frame)
            del self.buffer[:FRAME_SIZE]

        return frames


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record raw sensor frames from the ESP-NOW USB receiver."
    )
    parser.add_argument("--port", required=True, help="Receiver serial port, e.g. COM5 or /dev/ttyACM0")
    parser.add_argument(
        "--pose", required=True, choices=CAPTURE_TYPES,
        help="Pose or simulated-motion label used for the default filename",
    )
    parser.add_argument("--output", type=Path, help="Output file (defaults to test_data/<pose>.txt)")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--overwrite", action="store_true", help="Replace an existing output file")
    return parser.parse_args()


def main():
    args = parse_args()
    output = args.output or DEFAULT_OUTPUT_DIR / OUTPUT_NAMES[args.pose]

    try:
        import serial
    except ImportError as exc:
        raise SystemExit("pyserial is required; install it with: pip install pyserial") from exc

    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        ser = serial.Serial(args.port, args.baudrate, timeout=0.1)
    except (serial.SerialException, ValueError) as exc:
        raise SystemExit(f"Could not open receiver port {args.port}: {exc}") from exc

    mode = "wb" if args.overwrite else "xb"
    decoder = FrameDecoder()
    frame_count = 0

    try:
        with ser, output.open(mode) as capture:
            print(f"Recording {args.pose} frames from {args.port} to {output}")
            if args.pose == "simulated":
                print("Recording simulated motion; press Ctrl+C to stop.")
            else:
                print("Hold the pose steady; press Ctrl+C to stop.")
            while True:
                for frame in decoder.feed(ser.read(4096)):
                    capture.write(frame)
                    frame_count += 1
                capture.flush()
    except KeyboardInterrupt:
        print(f"\nSaved {frame_count} frames ({frame_count * FRAME_SIZE} bytes) to {output}")
    except FileExistsError:
        raise SystemExit(f"{output} already exists; choose another path or pass --overwrite")
    finally:
        if ser.is_open:
            ser.close()


if __name__ == "__main__":
    main()
