#!/usr/bin/env python3
"""Plot recorded measurements, without interpolation or simulated motor data.

On this workstation:
PYTHONNOUSERSITE=1 /usr/bin/python3 tests/plot_motor_tuning.py
"""
import argparse
import csv
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load(path):
    with path.open() as file:
        rows = list(csv.DictReader(file))
    return {
        "time": [int(row["time_us"]) / 1000000 for row in rows],
        "position": [int(row["position"]) for row in rows],
        "target": [int(row["target_millicounts"]) / 1000 for row in rows],
        "pwm": [int(row["power"]) / 10 for row in rows],
        "state": [int(row["state"]) for row in rows],
        "status": rows[-1]["status"],
    }


def comparison(folder, runs, zoom=None):
    fig, axes = plt.subplots(3, len(runs), figsize=(6.5 * len(runs), 9), sharex="col", constrained_layout=True)
    colors = ["#1565c0", "#00816d", "#8e44ad", "#a52a2a", "#424242"]
    gains = {1: 20, 2: 20, 3: 10, 4: 5, 5: 10}
    all_errors = [position-target for run in runs.values()
                  for position, target in zip(run["position"], run["target"])]
    for col, (number, run) in enumerate(runs.items()):
        time = run["time"]
        axes[0, col].plot(time, run["target"], "--", color="#333333", lw=1.7, label="Target")
        axes[0, col].step(time, run["position"], where="post", color=colors[col], lw=1.4, label="Encoder")
        kd = 0.8 if number == 5 else 0.4
        axes[0, col].set_title(f"Profile {number}: Kp = {gains[number]}, Kd = {kd}\nSpeed interval: {'10' if number == 1 else '400'} ms")
        axes[0, col].set_ylabel("Position (encoder counts)")
        axes[0, col].legend(loc="upper left")
        errors = [position-target for position, target in zip(run["position"], run["target"])]
        axes[1, col].plot(time, errors, color=colors[col], lw=1)
        axes[1, col].axhline(0, color="#333333", lw=0.8)
        axes[1, col].set_ylabel("Actual − target (counts)")
        axes[2, col].step(time, run["pwm"], where="post", color="#a65d00", lw=1)
        axes[2, col].set_ylabel("Commanded PWM (%)")
        axes[2, col].set_xlabel("Time since start (s)")
        axes[2, col].set_ylim(-0.15, 5.25)
        for row in range(3):
            axes[row, col].grid(True, alpha=0.22)
            axes[row, col].set_xlim(0, zoom or 40)
        if zoom:
            axes[0, col].set_ylim(-2, zoom * 106 / 40 + 5)
            axes[1, col].set_ylim(-3, 3)
        else:
            axes[0, col].set_ylim(-3, 110)
            axes[1, col].set_ylim(min(all_errors) - 0.5, max(all_errors) + 0.5)
            axes[0, col].annotate(f"END at {time[-1]:.2f} s\n{run['position'][-1]} counts",
                                  xy=(time[-1], run["position"][-1]),
                                  xytext=(22, 65), arrowprops={"arrowstyle": "->", "color": "#555555"})
    title = "Measured motor response" if not zoom else f"Measured motor response — first {zoom:g} seconds"
    fig.suptitle(title + "\n106-count / 40-second target; 5% PWM ceiling", fontsize=15)
    name = "response" if not zoom else "response_closeup"
    if len(runs) > 2:
        name += "_comparison"
    fig.savefig(folder / f"{name}.png", dpi=160)
    fig.savefig(folder / f"{name}.pdf")
    plt.close(fig)


def early_stop(folder, run):
    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True, constrained_layout=True)
    axes[0].plot(run["time"], run["target"], "--", color="#333333", label="Target")
    axes[0].step(run["time"], run["position"], where="post", color="#a52a2a", label="Encoder")
    axes[0].set_ylabel("Position (counts)")
    axes[0].legend()
    axes[1].step(run["time"], run["pwm"], where="post", color="#a65d00")
    axes[1].set_ylabel("Commanded PWM (%)")
    axes[1].set_xlabel("Time since start (s)")
    axes[1].set_ylim(-0.15, 5.25)
    for ax in axes:
        ax.grid(True, alpha=0.22)
        ax.set_xlim(0, 1)
        ax.axvline(run["time"][-1], color="#a52a2a", linestyle=":")
    fig.suptitle("Profile 3 — incomplete trial, not a full tracking response\n"
                 f"END stop at {run['time'][-1]:.3f} s; user observed about 10° of movement", fontsize=13)
    fig.savefig(folder / "profile3_early_stop.png", dpi=160)
    fig.savefig(folder / "profile3_early_stop.pdf")
    plt.close(fig)


def pause_plot(folder, run):
    intervals = []
    start = None
    for index, (power, state) in enumerate(zip(run["pwm"], run["state"])):
        if power == 0 and state == 2:
            if start is None:
                start = index
        elif start is not None:
            intervals.append((run["time"][index] - run["time"][start], start, index))
            start = None
    if not intervals:
        return
    duration, a, b = max(intervals)
    left, right = max(0, run["time"][a] - 2), min(run["time"][-1], run["time"][b] + 2)
    indices = [i for i, t in enumerate(run["time"]) if left <= t <= right]
    time = [run["time"][i] for i in indices]
    position = [run["position"][i] for i in indices]
    target = [run["target"][i] for i in indices]
    power = [run["pwm"][i] for i in indices]
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, constrained_layout=True)
    axes[0].plot(time, target, "--", color="#333333", lw=2, label="Moving target")
    axes[0].step(time, position, where="post", color="#7c3fa0", lw=2, label="Encoder position")
    axes[0].set_ylabel("Position (encoder counts)")
    axes[0].legend(loc="upper right")
    axes[0].set_ylim(min(position + target)-1, max(position + target)+4)
    axes[1].step(time, power, where="post", color="#a65d00", lw=1.8)
    axes[1].set_ylabel("Commanded PWM (%)")
    axes[1].set_xlabel("Time since start (s)")
    axes[1].set_ylim(-0.12, max(3, max(power) + 0.5))
    for ax in axes:
        ax.axvspan(run["time"][a], run["time"][b], color="#e4a64a", alpha=0.18)
        ax.set_xlim(left, right)
        ax.grid(True, alpha=0.2)
    axes[1].annotate("", xy=(run["time"][a], 2.5), xytext=(run["time"][b], 2.5),
                     arrowprops={"arrowstyle": "<->", "color": "#714307"})
    axes[1].text((run["time"][a]+run["time"][b])/2, 2.65,
                 f"PWM zero for {duration:.2f} s", ha="center", color="#714307")
    axes[0].annotate("Encoder advances after drive is removed,\nthen waits while the target catches up",
                     xy=(run["time"][a] + 0.1, run["position"][b]),
                     xytext=(left + 0.15, max(position + target) + 2.2),
                     arrowprops={"arrowstyle": "->", "color": "#555555"}, fontsize=10)
    fig.suptitle("The pause after PWM drops — recorded profile 3 response\n"
                 "Kp = 10, Kd = 0.4; forward drive or coast only", fontsize=14)
    fig.savefig(folder / "profile3_pause.png", dpi=160)
    fig.savefig(folder / "profile3_pause.pdf")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="?", type=Path,
                        default=Path(__file__).resolve().parents[1] / "build/tuning/comparison")
    parser.add_argument("--extra", action="append", type=Path, default=[],
                        help="Add a completed profile CSV to the comparison")
    args = parser.parse_args()
    runs = {number: load(args.folder / f"profile{number}/profile_{number}.csv") for number in (1, 2)}
    for path in args.extra:
        with path.open() as file:
            number = int(next(csv.DictReader(file))["profile"])
        runs[number] = load(path)
    comparison(args.folder, runs)
    comparison(args.folder, runs, zoom=10)
    if 3 in runs:
        pause_plot(args.folder, runs[3])
    early_stop(args.folder, load(args.folder / "profile3/profile_3.csv"))
    suffix = "_comparison" if len(runs) > 2 else ""
    print(args.folder / f"response{suffix}.png")
    print(args.folder / f"response_closeup{suffix}.png")
    print(args.folder / "profile3_early_stop.png")


if __name__ == "__main__":
    main()
