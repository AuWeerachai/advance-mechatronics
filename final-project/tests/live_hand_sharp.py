#!/usr/bin/python3
"""Plot the raw ball Sharp reading on A0/PA3."""
from collections import deque
from pathlib import Path
import os
import queue
import subprocess
import tempfile
import threading
import tkinter as tk

PROJECT = Path(__file__).resolve().parents[1]
SDK = Path(os.environ.get(
    "STM32CUBE_PROGRAMMER_HOME",
    Path.home() / "Desktop/cmu-embedded/.tools/STM32CubeProgrammer",
))
WINDOW_SECONDS = 20
BALL_COLOR = "#b34408"


def open_reader():
    source = PROJECT / "tests/read_hand_adc.cpp"
    calibration = PROJECT / "src/ball_calibration.c"
    inputs = (source, calibration, PROJECT / "src/config_sensor.h", PROJECT / "src/sensors.h")
    reader = PROJECT / "build/read_hand_adc"
    reader.parent.mkdir(exist_ok=True)
    if not reader.exists() or reader.stat().st_mtime_ns < max(p.stat().st_mtime_ns for p in inputs):
        with tempfile.TemporaryDirectory(dir=reader.parent) as folder:
            output = Path(folder) / reader.name
            subprocess.run([
                "g++", "-std=c++17", "-O2", str(source), str(calibration), "-I" + str(PROJECT / "src"),
                "-I" + str(SDK / "api/include"),
                "-L" + str(SDK / "lib"), "-Wl,--disable-new-dtags,-rpath," + str(SDK / "lib"),
                "-lCubeProgrammer_API", "-o", str(output),
            ], check=True)
            output.replace(reader)
    return subprocess.Popen(
        [str(reader), str(SDK / "bin") + "/"], cwd=SDK / "bin", stdin=subprocess.PIPE,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
    )


def main():
    root = tk.Tk()
    root.title("Ball Sharp live plot")
    root.geometry("950x480")
    root.minsize(540, 320)
    status = tk.StringVar(value="Connecting to the ball Sharp on A0/PA3…")
    tk.Label(root, textvariable=status, anchor="w", font=("Sans", 16)).pack(fill="x", padx=14, pady=8)
    graph = tk.Canvas(root, bg="white", highlightthickness=0)
    graph.pack(fill="both", expand=True)
    rows = deque()
    messages = queue.SimpleQueue()
    try:
        reader = open_reader()
    except (OSError, subprocess.CalledProcessError) as exc:
        status.set(f"Could not start the ADC reader: {exc}")
        print(status.get(), flush=True)
        root.mainloop()
        return

    def receive():
        reason = "ST-LINK disconnected. Reconnect and reopen the plot."
        for line in reader.stdout:
            try:
                seconds, ball, mm = line.strip().split(",")
                messages.put((float(seconds), int(ball), int(mm)))
            except ValueError:
                if line.strip():
                    reason = line.strip()
        messages.put(reason)

    def draw():
        width, height = graph.winfo_width(), graph.winfo_height()
        left, right, top, bottom = 62, width - 24, 26, height - 42
        if right <= left or bottom <= top:
            return
        graph.delete("all")
        end = max(WINDOW_SECONDS, rows[-1][0]) if rows else WINDOW_SECONDS
        start = end - WINDOW_SECONDS
        while rows and rows[0][0] < start:
            rows.popleft()
        for value in (0, 1000, 2000, 3000, 4095):
            y = bottom - value / 4095 * (bottom - top)
            graph.create_line(left, y, right, y, fill="#dadfe4")
            graph.create_text(left - 8, y, text=str(value), anchor="e")
        for offset in range(0, WINDOW_SECONDS + 1, 5):
            x = left + offset / WINDOW_SECONDS * (right - left)
            graph.create_text(x, bottom + 12, text=f"{start + offset:.0f}")
        graph.create_text(left, 10, text="Raw ADC (counts)", anchor="w")
        graph.create_text((left + right) / 2, height - 9, text="Elapsed time (seconds)")
        if len(rows) >= 2:
            points = [(left + (t - start) / WINDOW_SECONDS * (right - left),
                       bottom - ball / 4095 * (bottom - top)) for t, ball, _ in rows]
            graph.create_line(points, fill=BALL_COLOR, width=2)

    last_print_second = -1

    def refresh():
        nonlocal last_print_second
        error = None
        while not messages.empty():
            item = messages.get()
            if isinstance(item, str):
                error = item
            else:
                rows.append(item)
        if rows:
            t, ball, mm = rows[-1]
            distance = f"{mm / 10:.1f} cm from face" if mm else "out of range"
            status.set(f"Ball Sharp (A0/PA3)   ·   Raw ADC {ball}   ·   {distance}")
            if int(t) > last_print_second:
                print(f"{t:.1f} s  Ball ADC {ball}  |  {distance}", flush=True)
                last_print_second = int(t)
        draw()
        if error is None:
            root.after(80, refresh)
        else:
            status.set(error)
            print(error, flush=True)

    threading.Thread(target=receive, daemon=True).start()
    root.after(80, refresh)
    try:
        root.mainloop()
    finally:
        reader.stdin.close()
        try:
            reader.wait(timeout=2)
        except subprocess.TimeoutExpired:
            reader.terminate()
            reader.wait()


if __name__ == "__main__":
    main()
