import tempfile
import unittest
from pathlib import Path
from tune_motor import parse_sample, summarize, run_trial


def sample(time, position, power, state=2, reason="Following timed position target"):
    return {"profile": 2, "state": state, "time_us": time,
            "position": position, "target_millicounts": time * 106 // 40000,
            "power": power, "start": int(position == 0), "end": int(position == 106),
            "status": reason}


class FakePort:
    def __init__(self, ready, samples):
        self.ready = ready
        self.samples = iter(samples)
        self.commands = []

    def send(self, text):
        self.commands.append(text)

    def wait_for(self, condition):
        assert condition(self.ready)
        return self.ready

    def sample(self):
        return next(self.samples)


class TuningTests(unittest.TestCase):
    def test_parse(self):
        self.assertIsNone(parse_sample("Encoder: 0 | AB: 2"))
        self.assertIsNone(parse_sample("T,2,2,10,bad,0,20,1,0,test"))
        row = parse_sample("T,2,2,10000,-1,26,20,1,0,status, with comma\r\n")
        self.assertEqual(row["position"], -1)
        self.assertEqual(row["status"], "status, with comma")

    def test_summary(self):
        rows = [sample(0, 0, 0), sample(10000, 0, 10), sample(20000, 1, 20),
                sample(40000000, 106, 0, 0, "Reached END; check elapsed time")]
        result = summarize(rows)
        self.assertTrue(result["completed"])
        self.assertTrue(result["valid_for_comparison"])
        self.assertEqual(result["time_error_s"], 0)
        self.assertEqual(result["mean_pwm_step_units"], 10)
        self.assertAlmostEqual(result["zero_pwm_percent"], 100/3)
        rows[-1]["status"] = "No encoder movement: check wiring or available drive"
        self.assertFalse(summarize(rows)["completed"])

    def test_early_end_is_not_a_successful_tuning_result(self):
        rows = [sample(10000, 0, 10), sample(20000, 0, 20),
                sample(784926, 0, 0, 0, "Reached END; check elapsed time")]
        result = summarize(rows)
        self.assertTrue(result["completed"])
        self.assertFalse(result["valid_for_comparison"])

    def test_run_requires_start(self):
        ready = sample(0, 3, 0, 0, "Tuning profile selected; m at START to run")
        port = FakePort(ready, [])
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(RuntimeError):
                run_trial(port, 2, Path(folder))
        self.assertNotIn("m", port.commands)

    def test_run_logs_success(self):
        ready = sample(0, 0, 0, 0, "Tuning profile selected; m at START to run")
        rows = [sample(10000, 0, 10), sample(20000, 0, 20),
                sample(40000000, 106, 0, 0, "Reached END; check elapsed time")]
        port = FakePort(ready, rows)
        with tempfile.TemporaryDirectory() as folder:
            result = run_trial(port, 2, Path(folder))
            self.assertTrue(result["completed"])
            self.assertTrue((Path(folder) / "profile_2.csv").exists())
            self.assertNotIn(b"\r", (Path(folder) / "profile_2.csv").read_bytes())
            self.assertTrue((Path(folder) / "profile_2.json").exists())
        self.assertEqual(port.commands, ["xt2", "m"])


if __name__ == "__main__":
    unittest.main()
