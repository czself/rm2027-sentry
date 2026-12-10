import unittest
from types import SimpleNamespace

import camera_pitch_capture as capture


def samples(sign=1, response="settled"):
    for i in range(151):
        t = i * 20
        elapsed = t - 600
        target = 5 if elapsed >= 0 else 0
        ref = min(5, max(0, elapsed * 0.018))
        pitch = min(5, max(0, elapsed * 0.0125))
        if response == "undershoot":
            pitch = min(pitch, 4.4) if elapsed < 550 else 3.7
        if response == "late" and elapsed < 1480:
            pitch = min(pitch, 4.75)
        yield (t, 1, 1, i, 0, sign * target, sign * ref, sign * pitch,
               0, 0, 1234, 0.45, 15, 0, 0.15, 10, 12, 0)


def encode(values):
    return capture.FRAME.pack(*values) + capture.TAIL


class CameraPitchCaptureTest(unittest.TestCase):
    def setUp(self):
        self.args = SimpleNamespace(loop="angle", pre=0.4, window=1.5, dwell=0.25,
                                    min_step=0.75, tol=0.2, command_tol=0.15)

    def score(self, **kwargs):
        rows = [dict(zip(capture.FIELDS, row)) for row in samples(**kwargs)]
        return capture.score_response(rows, self.args)

    def test_overshoot_uses_command_and_settling_requires_dwell(self):
        score = self.score(response="undershoot")
        self.assertEqual(score["overshoot_pct"], 0)
        self.assertAlmostEqual(score["steady_error"], 1.3)
        self.assertIsNone(score["settling_s"])
        self.assertIsNone(self.score(response="late")["settling_s"])
        for sign in (1, -1):
            with self.subTest(sign=sign):
                score = self.score(sign=sign)
                self.assertEqual(score["step"], sign * 5)
                self.assertEqual(score["settling_s"], 0.4)

    def test_rejects_changed_gains_lost_following_and_time_gaps(self):
        for key, value, reason in (
            ("following", 0, "丢失"),
            ("armed", 0, "解除使能"),
            ("ps_kp", 13, "增益发生变化"),
            ("time_ms", 20, "时间跳变"),
            ("goal_deg", -1, "目标在窗口内反转"),
        ):
            with self.subTest(key=key):
                rows = [dict(zip(capture.FIELDS, row)) for row in samples()]
                rows[50][key] = value
                with self.assertRaisesRegex(ValueError, reason):
                    capture.score_response(rows, self.args)

    def test_speed_uses_velocity_reference_and_gyro(self):
        self.args.loop = "speed"
        self.args.min_step = 3
        self.args.tol = 1
        self.args.command_tol = 0.8
        rows = [dict(zip(capture.FIELDS, row)) for row in samples()]
        for row in rows:
            row["speed_ref_dps"] = 2 * row["goal_deg"]
            row["gyro_dps"] = 2 * row["pitch_deg"]
        report = capture.score_response(rows, self.args)
        self.assertEqual(report["units"], "deg/s")
        self.assertEqual(report["target"], 10)
        self.assertEqual(report["settling_s"], 0.36)

    def test_exact_framing_with_partial_and_wrong_width_frames(self):
        frames = list(samples())[:7]
        wrong = b"".join(b"\0" * ((54 - 18) * 4) + encode(row) for row in frames)
        # Attach where an old 54-channel frame happens to have 72 payload bytes left.
        wrong = wrong[(54 - 18) * 4:]
        valid = encode(frames[0])[28:] + b"".join(map(encode, frames[1:]))
        for size in (1, 2, 3, 7, 19, 76, 83, 4096):
            with self.subTest(size=size):
                decoder = capture.FrameDecoder()
                for start in range(0, len(wrong), size):
                    self.assertEqual(list(decoder.feed(wrong[start:start + size])), [])
                self.assertEqual(decoder.payload_sizes, {54 * 4: len(frames) - 1})
                recovered = [values for start in range(0, len(valid), size)
                             for values in decoder.feed(valid[start:start + size])]
                self.assertEqual([values[0] for values in recovered], [20, 40, 60, 80, 100])

    def test_decodes_appended_motor_feedback(self):
        legacy = list(samples())[:7]
        updated = [(*row, -1234, 42, 170.5) for row in legacy]
        stream = b"".join(capture.MOTOR_FRAME.pack(*row) + capture.TAIL for row in updated)
        for size in (1, 17, 83, 4096):
            with self.subTest(size=size):
                decoder = capture.FrameDecoder()
                recovered = [row for start in range(0, len(stream), size)
                             for row in decoder.feed(stream[start:start + size])]
                self.assertEqual([row[0] for row in recovered], [20, 40, 60, 80, 100])
                self.assertTrue(all(row[-3:] == (-1234, 42, 170.5) for row in recovered))


if __name__ == "__main__":
    unittest.main()
