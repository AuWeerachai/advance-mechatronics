#!/usr/bin/python3
"""Measure the fan RPM that holds the ball at each height using motion_bench.bin.

Build and flash the motion-bench target before running this script. Place the ball
at rest on the bottom support. All distances are measured from the sensor face.
Results go in build/fan_logs/hover_sweep_<timestamp>/. Ctrl-C stops the run.
"""
import argparse
from collections import deque, namedtuple
import csv
import ctypes
from datetime import datetime
from pathlib import Path
from statistics import median
import subprocess
from tempfile import TemporaryDirectory
import time
from queue import SimpleQueue
from threading import Event, Thread

import serial
from motion_lab import slope, verify_fan_stopped

ROOT = Path(__file__).resolve().parents[1]
PORT = "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066BFF323239524257132209-if02"
TARGETS = (20, 30, 40, 50, 60, 67.5)  # Last ruler calibration is 70 cm from the back.
TOLERANCE_CM = 1.5
FLOOR_CLEARANCE_CM = 3.0
APPROACH_CM_S = 2.0
HOLD_S = 2.0
SAMPLE = namedtuple("Sample", "stamp raw adc rpm applied duty mm stop")


def push(events, item):
    if events is not None:
        events.put(item)


def load_controller(folder):
    # Use the game's actual C height controller. The bench runs the inner tach loop.
    library = Path(folder) / "height.so"
    subprocess.run(["cc", "-std=c11", "-O0", "-shared", "-fPIC",
                    str(ROOT / "src/ball_height_control.c"), "-o", str(library)], check=True)
    pid = ctypes.CDLL(str(library))
    pid.requestHeightRPM.argtypes = [ctypes.c_uint32] * 5
    pid.requestHeightRPM.restype = ctypes.c_uint32
    pid.resetBallHeightControl.argtypes = []
    pid.resetBallHeightControl.restype = None
    pid.resetBallHeightControl()
    return pid


def receive(port, mode):
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        parts = port.readline().split()
        if len(parts) == 9 and parts[0] == mode:
            sample = SAMPLE(*map(int, parts[1:]))
            if sample.stop:
                raise RuntimeError(f"Bench stopped, reason {sample.stop}.")
            return sample
    raise RuntimeError(f"No fresh {mode.decode()} telemetry. Check the port and motion_bench.bin.")


def resting_distance(port):
    port.write(b"d")
    readings = []
    start = time.monotonic()
    while time.monotonic() - start < 1.5:
        s = receive(port, b"D")
        if s.rpm or s.duty or s.applied:
            raise RuntimeError("Fan moved during the resting-position measurement.")
        if s.mm:
            readings.append(s.mm / 10)
    if len(readings) < 50:
        raise RuntimeError("Too few valid resting-ball readings.")
    return median(readings)


def steady(window, target, seconds):
    if len(window) < 2 or window[-1][0] - window[0][0] < seconds:
        return False
    positions = [(t,cm) for t,cm,_ in window]
    speeds = [rpm for _,_,rpm in window]
    return (all(abs(cm-target) <= TOLERANCE_CM for _,cm in positions)
            and max(cm for _,cm in positions)-min(cm for _,cm in positions) <= 2
            and abs(slope(positions)) <= 1 and min(speeds) > 0
            and max(speeds)-min(speeds) <= 150)


def measure_target(port, pid, target, start_cm, floor_cm, samples, summary, events, cancel, run_start,
                   probe_rpm=None):
    reference = start_cm
    direction = 1 if target > start_cm else -1
    window = deque()
    fixed_rpm = None
    probe_started = None
    request = 3500
    previous = None
    missing_since = no_tach_since = None
    began = time.monotonic()
    last_print = -2
    overshoot = 0
    last_cm = start_cm
    seen_tach = False
    step_time = 0.0
    label = "from below" if start_cm > target else "from above"
    push(events, ("stage", f"Goal {target:g} cm {label}   ·   dashed line = ramped command"))
    while time.monotonic() - began < 48:
        if cancel.is_set():
            raise InterruptedError("Stopped by user.")
        s = receive(port, b"D")
        dt = 0 if previous is None else ((s.stamp - previous) & 0xffffffff) / 1e6
        previous = s.stamp
        if dt > .2:
            raise RuntimeError("Ball telemetry gap exceeded 0.2 s.")
        step_time += dt
        t = time.monotonic() - began
        cm = s.mm / 10
        if s.rpm:
            seen_tach = True
            no_tach_since = None
        elif no_tach_since is None:
            no_tach_since = t
        elif t-no_tach_since > (4 if seen_tach else 8):
            raise RuntimeError("Fan tachometer stopped reporting rotation.")
        if cm and cm < 17.5:
            raise RuntimeError(f"Ball reached the near calibration limit ({cm:.1f} cm).")
        if not cm:
            window.clear()
            fixed_rpm = None
            if missing_since is None:
                missing_since = t
            if t-missing_since >= .3:
                raise RuntimeError("Ball outside the sensor range for 0.3 s.")
        else:
            missing_since = None
            last_cm = cm
            overshoot = max(overshoot, direction*(cm-target))
            # Advance gently. If the ball lags by 3 cm, let it catch up first.
            step = min(abs(target-reference), APPROACH_CM_S*dt)
            if abs(cm-reference) <= 3 or (target-reference)*(cm-reference) > 0:
                reference += step if target >= reference else -step
            feedback = pid.requestHeightRPM(round(reference*10), s.mm, s.rpm, s.stamp, s.duty>=1000)
            in_band = abs(cm-target)<=TOLERANCE_CM and cm<floor_cm-1.5 and s.rpm>0
            if probe_rpm is not None and probe_started is None and in_band:
                fixed_rpm = probe_rpm
                probe_started = step_time
                window.clear()
                push(events, ("stage", f"Testing fixed {fixed_rpm} RPM at {target:g} cm {label}"))
            if probe_started is not None:
                fixed_rpm = probe_rpm
            if dt > .04 or not in_band:
                window.clear()
                if probe_started is None:
                    fixed_rpm = None
            elif fixed_rpm is None or (s.applied==fixed_rpm and abs(s.rpm-fixed_rpm)<=150):
                window.append((step_time,cm,s.rpm))
                # Pick a candidate during a short quiet interval, then independently
                # require a full two seconds of stable height at the fixed request.
                duration = .6 if fixed_rpm is None else HOLD_S
                while len(window)>1 and step_time-window[1][0]>=duration:
                    window.popleft()
                if steady(window,target,duration):
                    speeds = [row[2] for row in window]
                    if fixed_rpm is None:
                        fixed_rpm = round(median(speeds))
                        window.clear()
                        push(events, ("stage", f"Checking fixed {fixed_rpm} RPM at {target:g} cm {label}"))
                    else:
                        measured = round(median(speeds))
                        summary.writerow((target,"verified",measured,fixed_rpm,min(speeds),max(speeds),
                                          round(median(row[1] for row in window),2),round(overshoot,2)))
                        print(f"{target:g} cm verified at {measured} RPM. Peak overshoot {overshoot:.1f} cm.",flush=True)
                        samples.writerow((target,round(t,3),s.stamp,round(reference,2),cm,s.raw,s.adc,
                                          fixed_rpm,s.applied,s.rpm,s.duty,"verified"))
                        return last_cm
            elif fixed_rpm is not None:
                window.clear()
            request = feedback if fixed_rpm is None else fixed_rpm
        port.write(f"r{request}\n".encode())
        phase = "verify" if fixed_rpm is not None else "approach/settle"
        samples.writerow((target,round(t,3),s.stamp,round(reference,2),cm,s.raw,s.adc,request,s.applied,s.rpm,s.duty,phase))
        push(events, (time.monotonic()-run_start,reference,cm or None,s.raw,s.adc,request,s.rpm,s.duty,t))
        if probe_started is not None and step_time-probe_started>=6:
            summary.writerow((target,"no steady hold in fixed-speed trial","",probe_rpm,"","","",round(overshoot,2)))
            print(f"Fixed {probe_rpm} RPM trial ended at {last_cm:.1f} cm without a verified hold.",flush=True)
            return last_cm
        if t-last_print>=2:
            print(f"{target:g} cm | reference {reference:.1f} | ball {cm:.1f} | tach {s.rpm} RPM | {phase}",flush=True)
            last_print=t
    summary.writerow((target,"no steady hold","","","","","",round(overshoot,2)))
    print(f"{target:g} cm: no verified hover in 48 seconds.",flush=True)
    return last_cm


def run(args, events, cancel):
    folder=ROOT / "build/fan_logs" / datetime.now().strftime("hover_sweep_%Y%m%d_%H%M%S_%f")
    with TemporaryDirectory() as tmp:
        pid=load_controller(tmp)
        with serial.Serial(args.port,115200,timeout=.1,write_timeout=.25,exclusive=True) as port:
            port.reset_input_buffer()
            receive(port,b"M")  # Identify bench firmware before sending any command.
            if not verify_fan_stopped(port.fileno())["confirmed"]:
                raise RuntimeError("Could not confirm zero fan speed and drive before the test.")
            try:
                floor=resting_distance(port)
                last_cm=floor
                folder.mkdir(parents=True)
                print(f"Resting ball {floor:.1f} cm. Results: {folder}",flush=True)
                with (folder/"samples.csv").open("x",buffering=1) as raw, (folder/"hover_rpm.csv").open("x",buffering=1) as out:
                    samples,summary=csv.writer(raw),csv.writer(out)
                    samples.writerow(("target_cm","step_s","mcu_us","reference_cm","ball_cm","raw_adc","filtered_adc",
                                      "requested_rpm","applied_request_rpm","tach_rpm","pwm_per_1000","phase"))
                    summary.writerow(("target_cm","status","median_tach_rpm","fixed_request_rpm","min_tach_rpm",
                                      "max_tach_rpm","median_ball_cm","peak_overshoot_cm"))
                    run_start=time.monotonic()
                    push(events, ("running", f"Resting ball {floor:.1f} cm"))
                    for index, target in enumerate(args.targets_cm):
                        if target > floor-FLOOR_CLEARANCE_CM:
                            summary.writerow((target,"too close to or below resting ball","","","","","",""))
                            print(f"Skipping {target:g} cm: resting position {floor:.1f} cm.",flush=True)
                        else:
                            probe = args.probe_rpm if index == len(args.targets_cm)-1 else None
                            last_cm=measure_target(port,pid,target,last_cm,floor,samples,summary,events,cancel,run_start,probe)
            finally:
                if not verify_fan_stopped(port.fileno())["confirmed"]:
                    raise RuntimeError("Fan stop could not be verified.")
                print("Fan stop verified.",flush=True)


def run_live(args):
    import tkinter as tk
    from demo_plot import DemoPlot
    root = tk.Tk()
    events, cancel = SimpleQueue(), Event()
    view = DemoPlot(root, events, Event(), cancel, 30, scrolling=True)
    root.title("Live hover test — ball height and fan RPM")
    view.start.pack_forget()
    errors = []
    def work():
        try:
            run(args, events, cancel)
            message = "Test ended. Fan stop verified."
        except (OSError, ValueError, RuntimeError) as exc:
            errors.append(exc)
            message = str(exc)
        print(message, flush=True)
        events.put(("finished", message))
    worker = Thread(target=work)
    root.update()
    print("Live plot displayed.", flush=True)
    worker.start()
    try:
        root.mainloop()
    finally:
        cancel.set()
        worker.join()
    if errors:
        raise errors[0]


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",default=PORT)
    parser.add_argument("--targets-cm", nargs="+", type=float, default=TARGETS)
    parser.add_argument("--live", action="store_true", help="Show the live position and RPM and a Stop fan button.")
    parser.add_argument("--probe-rpm",type=int,help="Test this fixed RPM inside the final target band.")
    args=parser.parse_args()
    if any(not 20 <= cm <= 67.5 for cm in args.targets_cm):
        parser.error("Targets must be within 20–67.5 cm of the sensor face.")
    if args.probe_rpm is not None and not 1 <= args.probe_rpm <= 6000:
        parser.error("Choose a fixed probe speed between 1 and 6000 RPM.")
    try:
        if args.live:
            run_live(args)
        else:
            run(args, None, Event())
    except (KeyboardInterrupt,OSError,RuntimeError,ValueError) as exc:
        raise SystemExit(str(exc) or "Interrupted.")
