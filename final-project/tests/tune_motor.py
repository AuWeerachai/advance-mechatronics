#!/usr/bin/env python3
"""Compare the position-test profiles over serial. Uses Python's standard library.

Close Arduino Serial Monitor first. Each run needs the arm at START.
No automatic reverse movement is performed. Ctrl-C sends x to stop.
"""
import argparse
import csv
import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import select
import statistics
import termios
import time

PROFILES = {
    1: "Kp=20, Kd=0.4, speed measured over 10 ms (baseline)",
    2: "Kp=20, Kd=0.4, speed measured over 400 ms",
    3: "Kp=10, Kd=0.4, speed measured over 400 ms",
    4: "Kp=5, Kd=0.4, speed measured over 400 ms",
    5: "Kp=10, Kd=0.8, speed measured over 400 ms",
}
FIELDS = ["profile", "state", "time_us", "position", "target_millicounts",
          "power", "start", "end", "status"]
EXPECTED_TRAVEL_COUNTS = 106
EXPECTED_TRAVEL_SECONDS = 40


def parse_sample(line):
    parts = line.strip().split(",", 9)
    if len(parts) != 10 or parts[0] != "T":
        return None
    try:
        values = [int(value) for value in parts[1:9]] + [parts[9]]
    except ValueError:
        return None
    return dict(zip(FIELDS, values))


class SerialPort:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            settings = termios.tcgetattr(self.fd)
            settings[0] = 0
            settings[1] = 0
            settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            settings[3] = 0
            settings[4] = termios.B115200
            settings[5] = termios.B115200
            settings[6][termios.VMIN] = 0
            settings[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except BaseException:
            os.close(self.fd)
            raise
        self.buffer = b""

    def send(self, text):
        data = text.encode("ascii")
        while data:
            if not select.select([], [self.fd], [], 1)[1]:
                raise TimeoutError("Serial write timed out")
            written = os.write(self.fd, data)
            if written == 0:
                raise OSError("Serial port disconnected")
            data = data[written:]

    def sample(self, timeout=2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            while b"\n" in self.buffer:
                line, self.buffer = self.buffer.split(b"\n", 1)
                sample = parse_sample(line.decode("ascii", errors="replace"))
                if sample is not None:
                    return sample
            remaining = deadline - time.monotonic()
            if remaining > 0 and select.select([self.fd], [], [], remaining)[0]:
                chunk = os.read(self.fd, 4096)
                if not chunk:
                    raise OSError("Serial port disconnected")
                self.buffer = (self.buffer + chunk)[-65536:]
        raise TimeoutError("No tuning data; check firmware and serial connection")

    def wait_for(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            sample = self.sample(min(2, max(0.01, deadline - time.monotonic())))
            if condition(sample):
                return sample
        raise TimeoutError("Firmware did not acknowledge the requested command")

    def close(self):
        try:
            self.send("xv")
            termios.tcdrain(self.fd)
        finally:
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            finally:
                os.close(self.fd)


def summarize(samples):
    moving = [row for row in samples if row["state"] == 2]
    if not moving:
        raise ValueError("No running samples were recorded")
    final = samples[-1]
    completed = final["status"] in ("Reached END; check elapsed time", "Reached encoder target")
    # Flag a premature END detection rather than ranking it as good tracking.
    # This is a host-side data-quality check; it does not bypass firmware stops.
    valid = (completed and final["position"] >= EXPECTED_TRAVEL_COUNTS * 0.85
             and final["time_us"] / 1000000 >= EXPECTED_TRAVEL_SECONDS * 0.85)
    errors = [row["position"] - row["target_millicounts"] / 1000 for row in moving]
    power_steps = [abs(b["power"] - a["power"]) for a, b in zip(moving, moving[1:])]
    gaps = []
    last_change = moving[0]["time_us"]
    for before, after in zip(moving, moving[1:]):
        if after["position"] != before["position"]:
            gaps.append((after["time_us"] - last_change) / 1000000)
            last_change = after["time_us"]
    gaps.append((final["time_us"] - last_change) / 1000000)
    return {
        "profile": final["profile"],
        "completed": completed,
        "valid_for_comparison": valid,
        "stop_reason": final["status"],
        "elapsed_s": final["time_us"] / 1000000,
        "time_error_s": final["time_us"] / 1000000 - EXPECTED_TRAVEL_SECONDS,
        "final_position_counts": final["position"],
        "rms_tracking_error_counts": math.sqrt(statistics.mean(x*x for x in errors)),
        "mean_pwm_step_units": statistics.mean(power_steps) if power_steps else 0,
        "zero_pwm_percent": 100 * sum(row["power"] == 0 for row in moving) / len(moving),
        "max_observed_count_gap_s": max(gaps),
        "samples": len(moving),
        "max_sample_gap_ms": max((b["time_us"] - a["time_us"]) / 1000
                                 for a, b in zip(moving, moving[1:])) if len(moving) > 1 else 0,
    }


def run_trial(port, profile, folder):
    port.send("xt" + str(profile))
    ready = port.wait_for(lambda row: row["profile"] == profile and row["state"] == 0
                         and row["status"] == "Tuning profile selected; m at START to run")
    if ready["start"] != 1 or ready["end"] != 0:
        raise RuntimeError("Place arm at START with END clear before starting a trial")
    print(f"Starting profile {profile}: {PROFILES[profile]}", flush=True)
    samples = []
    previous_report = -1
    started = False
    deadline = time.monotonic() + 50
    file = folder / f"profile_{profile}.csv"
    with file.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        port.send("m")
        while time.monotonic() < deadline:
            row = port.sample()
            if row["profile"] != profile:
                raise RuntimeError("Profile changed unexpectedly during trial")
            if row["state"] == 2:
                started = True
            if not started:
                continue
            samples.append(row)
            writer.writerow(row)
            second = row["time_us"] // 1000000
            if second // 5 != previous_report:
                previous_report = second // 5
                print(f"  {second}s: position={row['position']}, "
                      f"target={row['target_millicounts']/1000:.1f}, "
                      f"PWM={row['power']/10:.1f}%", flush=True)
                output.flush()
            if row["state"] == 0:
                result = summarize(samples)
                (folder / f"profile_{profile}.json").write_text(json.dumps(result, indent=2) + "\n")
                print(json.dumps(result, indent=2), flush=True)
                return result
    raise TimeoutError("Trial exceeded 50 seconds; stopping motor")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--profiles", default="1,2,3,4")
    parser.add_argument("--start", action="store_true", help="Start one selected profile without an Enter prompt")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    profiles = [int(value) for value in args.profiles.split(",")]
    if not profiles or any(value not in PROFILES for value in profiles):
        parser.error("Profiles must be chosen from 1,2,3,4,5")
    if args.start and len(profiles) != 1:
        parser.error("--start runs one profile; return the arm to START between trials")
    folder = args.output or Path(__file__).resolve().parents[1] / "build" / "tuning" / datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    port = SerialPort(args.port)
    results = []
    try:
        for profile in profiles:
            if not args.start:
                input(f"Return arm to START; press Enter for profile {profile}, or Ctrl-C to stop: ")
            result = run_trial(port, profile, folder)
            results.append(result)
            (folder / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
            if not result["valid_for_comparison"]:
                print("Trial incomplete or travel inconsistent; inspect the sensor/count readings before continuing.", flush=True)
                break
    finally:
        port.close()
    print(f"Saved readings to {folder}", flush=True)
    print("PWM variation and count gaps are comparison measures, not proof of smooth physical motion.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Stopped by user.")
