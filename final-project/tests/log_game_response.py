"""Record the live developer game, starting with the first button-started sample."""
import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

import serial

PORT = "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066BFF323239524257132209-if02"
FIELDS = ("time_us", "hand_cm", "command_mm", "ball_mm", "request_rpm", "tach_rpm",
          "pwm_per_1000", "air_pct", "fan_state", "hand_adc")


def record(seconds, wait):
    folder = Path(__file__).resolve().parents[1] / "build/fan_logs"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime("game_hand_%Y%m%d_%H%M%S_%f.csv")
    with serial.Serial(PORT, 115200, timeout=0.25, exclusive=True) as port:
        # Let ST-LINK deliver the bytes left in its USB buffer before this capture.
        time.sleep(0.25)
        port.reset_input_buffer()
        print("Listening for the external START button.", flush=True)
        deadline = time.monotonic() + wait
        with path.open("x", buffering=1) as output:
            writer = csv.writer(output)
            writer.writerow(("elapsed_s", *FIELDS))
            previous = None
            elapsed = 0
            last_print = -3
            while time.monotonic() < deadline:
                line = port.readline().decode("ascii", errors="replace").strip()
                if previous is not None and line.startswith(("STOPPED", "FAILED", "WELCOME", "QUEUE ERROR", "WON")):
                    break
                parts = line.split(",")
                if len(parts) != 1 + len(FIELDS) or parts[0] != "D":
                    continue
                try:
                    row = [int(x) for x in parts[1:]]
                except ValueError:
                    continue
                if previous is None:
                    print(f"Recording {path}", flush=True)
                    deadline = time.monotonic() + seconds + 2
                else:
                    elapsed += ((row[0] - previous) & 0xffffffff) / 1e6
                previous = row[0]
                writer.writerow((round(elapsed, 6), *row))
                if elapsed - last_print >= 3:
                    print(f"{elapsed:.1f}s  hand {row[1]} cm  ball command/measured "
                          f"{row[2]/10:.1f}/{row[3]/10:.1f} cm  fan request/tach "
                          f"{row[4]}/{row[5]} RPM  air {row[7]}%", flush=True)
                    last_print = elapsed
                if elapsed >= seconds:
                    break
    if previous is None:
        path.unlink()
        raise SystemExit("No developer-mode play samples received.")
    return path


def plot(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    def values(field, scale=1, missing_zero=False):
        series = [float(row[field]) * scale for row in rows]
        return [float("nan") if missing_zero and x == 0 else x for x in series]
    t = values("elapsed_s")
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8), layout="constrained")
    axes[0].plot(t, values("hand_cm", missing_zero=True), color="#126658")
    axes[0].set_ylabel("Hand (cm)")
    axes[1].step(t, values("command_mm", .1, True), where="post", label="Hand request")
    axes[1].plot(t, values("ball_mm", .1, True), label="Measured ball")
    axes[1].invert_yaxis()
    axes[1].set_ylabel("Ball distance (cm)")
    axes[1].legend()
    axes[2].plot(t, values("request_rpm"), label="Requested fan RPM")
    axes[2].plot(t, values("tach_rpm"), label="Tachometer")
    axes[2].set_ylabel("Fan (RPM)")
    axes[2].set_xlabel("Elapsed time (s)")
    axes[2].legend()
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle("Hand, ball and fan response during play")
    image = Path.home() / "Desktop" / (path.stem + ".png")
    fig.savefig(image, dpi=150)
    print(image, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=110)
    parser.add_argument("--plot", type=Path, metavar="CSV", help="Plot an existing hardware capture")
    parser.add_argument("--wait", type=float, default=90, help="Seconds to wait for the button")
    args = parser.parse_args()
    if args.seconds <= 0 or args.wait <= 0:
        parser.error("Both times must be positive.")
    plot(args.plot if args.plot else record(args.seconds, args.wait))
