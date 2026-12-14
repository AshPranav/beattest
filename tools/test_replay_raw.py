import struct
import unittest
from pathlib import Path

if __package__:
    from .replay_raw import (
        DEFAULT_DATA_DIR,
        FRAME_FORMAT,
        FRAME_SIZE,
        MAGIC,
        decode_receiver_frame,
        load_capture,
        prepare_replay,
    )
else:
    from replay_raw import (
        DEFAULT_DATA_DIR,
        FRAME_FORMAT,
        FRAME_SIZE,
        MAGIC,
        decode_receiver_frame,
        load_capture,
        prepare_replay,
    )


class ReceiverReplayTests(unittest.TestCase):
    def test_decodes_receiver_frame(self):
        values = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0] * 3
        frame_bytes = FRAME_FORMAT.pack(
            MAGIC, 2, 1, 3, 0, 123, *values, 1
        )
        frame = decode_receiver_frame(frame_bytes)
        self.assertEqual(frame.sequence_number, 123)
        self.assertEqual(frame.side, 1)
        self.assertTrue(frame.button_pressed)
        self.assertEqual(frame.sensors[0].quaternion, (1.0, 0.0, 0.0, 0.0))

    def test_rejects_malformed_receiver_frame(self):
        with self.assertRaisesRegex(ValueError, "sync marker"):
            decode_receiver_frame(bytes(FRAME_SIZE))

        with self.assertRaisesRegex(ValueError, "100 bytes"):
            decode_receiver_frame(b"short")

    def test_captured_pose_and_simulation_files_calibrate(self):
        names = (
            "straight_down.txt",
            "straight_sideways.txt",
            "straight_forward.txt",
            "simulated_received.txt",
        )
        paths = [DEFAULT_DATA_DIR / name for name in names]
        if not all(path.is_file() for path in paths):
            self.skipTest("receiver captures are not present in test_data/")

        captures = [load_capture(path) for path in paths]
        self.assertTrue(all(captures))
        replay = prepare_replay(paths[0], paths[1], paths[2], paths[3])
        self.assertTrue(replay.calibrator.calibrated)
        self.assertGreater(len(replay.simulation_frames), 1)
        self.assertEqual(replay.capture_counts["down"], len(captures[0]))
        self.assertEqual(replay.capture_counts["simulation"], len(captures[3]))

    def test_load_capture_rejects_partial_frame(self):
        import tempfile

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "partial.txt"
            path.write_bytes(struct.pack("<4s", MAGIC))
            with self.assertRaisesRegex(ValueError, "trailing bytes"):
                load_capture(path)


if __name__ == "__main__":
    unittest.main()
