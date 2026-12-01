#!/usr/bin/python3
"""Live ball-height demo using motion_bench.bin.

Repeat the measured height-range trial from the final-project directory:
python3 tests/demo.py --start --once --range-model --adaptive --motion-feedback --command-filter-s 0.6 --kp 24 --ki 10 --kd 12
"""
import argparse
import csv
from collections import deque
from datetime import datetime
import fcntl
import math
from pathlib import Path
import queue
from statistics import median
import termios
import threading
import time
import tkinter as tk

import serial
from demo_plot import DemoPlot
from motion_lab import verify_fan_stopped

PORT = "/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_066BFF323239524257132209-if02"
# Distance below the sensor face. The last step is 2.5 cm to reach the endpoint.
TARGETS_CM = (60, 50, 40, 30, 20, 17.5)
NEAR_CALIBRATION_LIMIT_CM = 17.5
HOLD_SECONDS = 5.0
FAN_START_TIMEOUT = 8.0  # Recorded starts took up to 6.74 s to report RPM.
FAN_STALL_TIMEOUT = 4.0

# One set of gains for the entire tube. Output is requested fan RPM.
HOVER_RPM = 3950
LOWER_LIFT_TRIM_RPM = 0
MAX_RPM = 6400
KP = 20.0       # RPM / cm
KI = 4.0        # RPM / (cm * second)
KD = 11.0       # RPM / (cm / second)
LED_PID = {}    # Optional absolute P, I and D gains for a bench target in cm.
LED_SPEED_SAMPLES = 15
LED_HOLD_TRIM = False
D_FILTER_S = 0.12
COMMAND_FILTER_S = 0.0
D_NOTCH_HZ = 0.0
FAR_KD = None
FAR_TRACKING = False
RANGE_MODEL = False
SPINUP = False
SPINUP_RPM = 3500

# Distance (cm), estimated hover RPM, and relative position gain from hardware runs.
# The lowest section had no reliable slope; use the observed slow-ball RPM there.
HEIGHT_RESPONSE = (
    (20, 4195, 0.80), (30, 4020, 0.83), (40, 4025, 1.00),
    (50, 4290, 1.54), (57, 4390, 1.00),
)


def range_settings(distance):
    if distance <= HEIGHT_RESPONSE[0][0]:
        return HEIGHT_RESPONSE[0][1:]
    for left, right in zip(HEIGHT_RESPONSE, HEIGHT_RESPONSE[1:]):
        if distance <= right[0]:
            fraction = (distance - left[0]) / (right[0] - left[0])
            return (left[1] + fraction * (right[1] - left[1]),
                    left[2] + fraction * (right[2] - left[2]))
    return HEIGHT_RESPONSE[-1][1:]


def hover_request(distance):
    if RANGE_MODEL:
        return range_settings(distance)[0]
    # Test a continuous trim between the 40 cm region and the low hover near 55 cm.
    lower_fraction = max(0.0, min(1.0, (distance - 40.0) / 15.0))
    return HOVER_RPM + LOWER_LIFT_TRIM_RPM * lower_fraction


class AdaptiveHeightGain:
    """Learn how much position correction is needed at each height during a run."""

    def __init__(self):
        # Gain at 20, 30, 40, 50 and 60 cm, interpolated between heights.
        self.gains = [1.0] * 5
        self.target = None
        self.elapsed = 0.0
        self.position = None

    def update(self, target, distance, dt, ready):
        if self.position is None or not ready or self.target != target:
            self.position = distance
            self.start = self.low = self.high = distance
            self.elapsed = 0.0
            self.target = target
        else:
            self.position += dt / (0.10 + dt) * (distance - self.position)
            self.low = min(self.low, self.position)
            self.high = max(self.high, self.position)
            self.elapsed += dt

        # Use a full swing of the observed 0.7 s oscillation before adjusting.
        if self.elapsed >= 0.8:
            error = self.start - target
            travel = self.start - self.position
            crossed_target = self.low < target - 1 and self.high > target + 1
            stayed_outside = self.low > target + 2 or self.high < target - 2
            change = 0.0
            if crossed_target:
                change = -0.15  # Swung across the target. Use a gentler correction here.
            elif stayed_outside and abs(error) > 3 and abs(travel) < min(2.0, 0.25 * abs(error)):
                change = 0.15   # Little net travel, even if it wobbled on one side.
            if change:
                left, fraction = self.height_index((self.start + self.position) / 2)
                for index, weight in ((left, 1 - fraction), (left + 1, fraction)):
                    self.gains[index] = max(0.6, min(1.6, self.gains[index] + weight * change))
            self.start = self.low = self.high = self.position
            self.elapsed = 0.0
        left, fraction = self.height_index(self.position)
        return (1 - fraction) * self.gains[left] + fraction * self.gains[left + 1]

    def height_index(self, distance):
        location = max(0.0, min(len(self.gains) - 1, (distance - 20) / 10))
        left = min(int(location), len(self.gains) - 2)
        return left, location - left


class PositionPID:
    def __init__(self, motion_feedback=False, adaptive=False):
        self.motion_feedback = motion_feedback
        self.adaptation = AdaptiveHeightGain() if adaptive else None
        self.gain_scale = 1.0
        self.samples = deque(maxlen=15)  # 0.28 s of ball motion at 50 Hz.
        self.sample_time = 0.0
        self.reference = None
        self.integral = 0.0
        self.previous_distance = None
        self.speed = 0.0
        self.notch_history = None
        self.far_target = None
        self.mean_error = 0.0
        self.led_target = None

    def damping_speed(self, dt):
        if D_NOTCH_HZ == 0 or dt == 0:
            return self.speed
        if self.notch_history is None:
            self.notch_history = (self.speed,) * 4
        x1, x2, y1, y2 = self.notch_history
        # Second-order notch, Q = 1. Only the D contribution uses this speed.
        w = math.tan(math.pi * D_NOTCH_HZ * dt)
        common = 1 + w * w
        middle = 2 * (w * w - 1)
        y = (common * (self.speed + x2) + middle * (x1 - y1) - (common - w) * y2) / (common + w)
        self.notch_history = (self.speed, x1, y, y1)
        # Keep one third of D at the center frequency, full D at low frequency.
        return (self.speed + 2 * y) / 3

    def update(self, target, distance, dt, rpm):
        gains = LED_PID.get(target)
        hold_trim = LED_HOLD_TRIM and gains is not None
        if hold_trim and target != self.led_target:
            self.integral = 0.0
        self.led_target = target
        # The sensor faces down: a ball below target has a larger distance.
        if self.reference is None or COMMAND_FILTER_S == 0.0:
            self.reference = target
        else:
            self.reference += dt / (COMMAND_FILTER_S + dt) * (target - self.reference)
        error = distance - self.reference
        far_tracking = FAR_TRACKING and 50 <= target <= 60
        if FAR_TRACKING and target != self.far_target:
            # Do not take lift learned at 60 cm into 50 cm or the closer positions.
            if far_tracking or self.far_target is not None:
                self.integral = 0.0
                self.mean_error = 0.0
            self.far_target = target if far_tracking else None
        if self.motion_feedback:
            self.sample_time += dt
            if self.previous_distance is None:
                self.samples.clear()
            self.samples.append((self.sample_time, distance))
            if len(self.samples) >= 5:
                # Fit a line to recent distances; one noisy sample has less influence.
                window = list(self.samples)[-LED_SPEED_SAMPLES:] if gains else self.samples
                center = sum(t for t, d in window) / len(window)
                self.speed = sum((t - center) * (d - distance) for t, d in window) / sum(
                    (t - center) ** 2 for t, d in window)
        elif self.previous_distance is not None:
            slope = (distance - self.previous_distance) / dt
            self.speed += dt / (D_FILTER_S + dt) * (slope - self.speed)
        if self.adaptation is not None:
            # Ignore startup, sensor gaps and the initial command ramp when learning.
            ready = (self.previous_distance is not None and rpm >= 3000
                     and abs(target - self.reference) < 2)
            self.gain_scale = self.adaptation.update(target, distance, dt, ready)
        if RANGE_MODEL:
            local_gain = range_settings(distance)[1]
            self.gain_scale = local_gain * (self.gain_scale if self.adaptation else 1.0)
        if self.previous_distance is None:
            self.notch_history = None
        self.previous_distance = distance

        damping = KD
        if FAR_KD is not None:
            fraction = max(0.0, min(1.0, (distance - 40) / 10))
            damping += fraction * (FAR_KD - KD)
        p, i, d = gains if gains is not None else (self.gain_scale * KP, self.gain_scale * KI, damping)
        hover = hover_request(self.reference if hold_trim else distance)
        base = hover + p * error + d * self.damping_speed(dt)
        integral_step = i * error * dt
        next_integral = self.integral + integral_step
        if far_tracking:
            # Near the fan, instantaneous velocity often reverses during one swing.
            # Integrate persistent position error and retain this bias through the swing.
            self.mean_error += dt / (0.45 + dt) * (error - self.mean_error)
            bias = 90 - 30 * (target - 50)  # More lift at 50 cm, less lift at 60 cm.
            base += bias
            next_integral = self.integral
            if rpm >= 3000:
                next_integral += 2 * (gains[1] if gains is not None else KI) * self.mean_error * dt
                next_integral = max(-350, min(350, next_integral))
                if target <= 55:
                    # At 45–55 cm, 100 RPM above 4290 predicted about 1.75 cm rise
                    # over the next half second. Ease off before stored airflow
                    # carries the ball past target while the fan is slowing down.
                    weight = max(0.0, min(1.0, (distance - 43) / 2, (57 - distance) / 2))
                    rise = max(0.0, (rpm - 4290) * 0.0175, -0.45 * self.speed)
                    overrun = max(0.0, rise - max(0.0, distance - target))
                    base -= weight * min(600, 65 * overrun)
        elif hold_trim:
            # Retain the learned hover correction through small crossings of the LED.
            # Bound the error accumulated during a long approach.
            trim_step = i * max(-6.0, min(6.0, error)) * dt if rpm else 0.0
            next_integral = max(-450.0, min(450.0, self.integral + trim_step))
        elif self.motion_feedback:
            # The fan took about 0.44 s to complete 90% of a downward RPM step.
            # Unwind the stored correction when it would push the ball past its target.
            braking_time = 0.45
            crossing = error * self.speed < 0 and abs(self.speed) * braking_time >= abs(error)
            if rpm == 0:
                next_integral = self.integral
            elif crossing and self.integral * error > 0:
                next_integral = self.integral * braking_time / (braking_time + dt)
            elif self.integral * error < 0:
                next_integral = self.integral * braking_time / (braking_time + dt) + integral_step
        output = base + next_integral
        if not ((output > MAX_RPM and error > 0) or (output < 0 and error < 0)):
            self.integral = next_integral
        return round(max(0, min(MAX_RPM, base + self.integral)))


def spin_up_fan(port, events, cancel):
    # Start the timed 60 cm step with a spinning fan. Check the real tachometer.
    began = last_packet = last_send = time.monotonic()
    settled = invalid = None
    events.put(("running", f"Fan spin-up to {SPINUP_RPM} RPM before the timed steps"))
    while not cancel.is_set():
        fields = port.readline().split()
        now = time.monotonic()
        if now - began > FAN_START_TIMEOUT + 2:
            return "Fan failed to settle at the spin-up speed."
        if len(fields) != 9 or fields[0] != b"D":
            if now - last_packet > 0.5:
                return "Lost distance telemetry during spin-up."
            continue
        last_packet = now
        _, raw, adc, rpm, applied, duty, mm, stop = map(int, fields[1:])
        if stop or (mm and mm < 10 * NEAR_CALIBRATION_LIMIT_CM):
            return "Board or near-distance limit stopped fan spin-up."
        if not mm:
            if invalid is None:
                invalid = now
            if now - invalid >= 0.3:
                return "Ball reading outside calibration during spin-up."
        else:
            invalid = None
        if now - last_send >= 0.04:
            port.write(f"r{SPINUP_RPM}\n".encode())
            last_send = now
        events.put((now - began, None, mm / 10 if mm else None, raw, adc, SPINUP_RPM, rpm, duty, 0))
        if applied == SPINUP_RPM and abs(rpm - SPINUP_RPM) <= 150 and mm:
            if settled is None:
                settled = now
            if now - settled >= 0.3:
                print(f"Spin-up took {now - began:.2f} s. Starting steps at {rpm} RPM.", flush=True)
                events.put(("running", "Timed height steps"))
                return None
        else:
            settled = None
    return "Stopped by user during spin-up."


def run_sequence(port, writer, events, cancel, reset_step_integral=False, motion_feedback=False, adaptive=False,
                 floor_limit_cm=None, middle_marks=None):
    if SPINUP:
        outcome = spin_up_fan(port, events, cancel)
        if outcome:
            return outcome
    pid = PositionPID(motion_feedback, adaptive)
    previous_stamp = None
    elapsed = 0.0
    last_packet = start_time = time.monotonic()
    request = 0
    last_send = 0.0
    last_print = -1
    no_tach_since = None
    fan_has_spun = False
    invalid_since = None
    near_limit_since = None
    previous_index = 0
    print(f"First target {TARGETS_CM[0]:.1f} cm", flush=True)
    while not cancel.is_set():
        fields = port.readline().split()
        now = time.monotonic()
        if len(fields) != 9 or fields[0] != b"D":
            if now - last_packet > 1.0:
                return "No fresh calibrated demo telemetry from the board."
            continue
        stamp, raw, adc, rpm, applied_rpm, duty, distance_mm, stop = map(int, fields[1:])
        last_packet = now
        if stop:
            return {1: "Board stopped: command timeout.", 2: "Board stopped: run timeout.",
                    3: "Board stopped: ball ADC out of range."}.get(stop, f"Board stop {stop}.")
        if previous_stamp is None and (applied_rpm == 0 or duty == 0):
            if now - start_time > 3:
                return "Board did not confirm the initial fan command."
            if distance_mm and now - last_send >= 0.02:
                error = distance_mm / 10 - TARGETS_CM[0]
                request = round(max(0, min(MAX_RPM, hover_request(distance_mm / 10) + KP * error)))
                port.write(f"r{request}\n".encode())
                last_send = now
            continue
        dt = 0.0 if previous_stamp is None else ((stamp - previous_stamp) & 0xffffffff) / 1e6
        if previous_stamp is not None and dt == 0:
            continue
        previous_stamp = stamp
        if dt > 0.2:
            return f"Stopped on a {dt:.3f} s gap in ball measurements."
        elapsed += dt
        index = min(int(elapsed / HOLD_SECONDS), len(TARGETS_CM) - 1)
        if reset_step_integral and index != previous_index:
            pid.integral = 0.0
        previous_index = index
        target = TARGETS_CM[index]
        step_time = elapsed - index * HOLD_SECONDS
        distance = distance_mm / 10 if distance_mm else None
        if floor_limit_cm is not None and distance is not None and distance > floor_limit_cm:
            distance = None
        # Above the closest calibrated point the Sharp can report a false descent.
        if distance is not None and distance < NEAR_CALIBRATION_LIMIT_CM:
            if near_limit_since is None:
                near_limit_since = stamp
            if ((stamp - near_limit_since) & 0xffffffff) >= 40000:
                return f"Stopped at {elapsed:.2f} s: ball crossed the near calibration limit."
        else:
            near_limit_since = None
        if distance is None:
            # Do not interpret an invalid distance as a ball at the top.
            pid.previous_distance = None
            pid.speed = 0
            if invalid_since is None:
                invalid_since = elapsed
            if elapsed - invalid_since >= 0.3:
                return "Ball distance outside the usable range for 0.3 s."
        else:
            invalid_since = None
            request = pid.update(target, distance, dt, rpm)

        if rpm > 0:
            fan_has_spun = True
        if request >= 2000 and rpm == 0:
            if no_tach_since is None:
                no_tach_since = elapsed
            limit = FAN_STALL_TIMEOUT if fan_has_spun else FAN_START_TIMEOUT
            if elapsed - no_tach_since >= limit:
                return f"No fan tach pulses for {limit:g} s while drive was requested."
        else:
            no_tach_since = None

        finished = elapsed >= len(TARGETS_CM) * HOLD_SECONDS
        if not finished and now - last_send >= 0.02:
            port.write(f"r{request}\n".encode())
            last_send = now
        row = (elapsed, target, distance, raw, adc, request, rpm, duty, step_time)
        log_row = (*row, round(pid.gain_scale, 4))
        if middle_marks is not None:
            mark = ""
            while not middle_marks.empty():
                clicked = middle_marks.get()
                if start_time <= clicked and abs(now - clicked) <= 0.1:
                    mark = "middle"
            if mark:
                estimate = f"{distance:.1f} cm" if distance is not None else "out of range"
                message = (f"At physical middle LED, {elapsed:.2f} s: raw ADC {raw}, "
                           f"filtered ADC {adc}, Sharp estimate {estimate}.")
                print(message, flush=True)
                events.put(("stage", message))
            log_row += (mark,)
        writer.writerow(log_row)
        events.put((*row, pid.gain_scale) if adaptive else row)
        if int(elapsed) != last_print:
            last_print = int(elapsed)
            measured = "out of range" if distance is None else f"{distance:.1f} cm"
            gain = f"  height gain {pid.gain_scale:.2f}x" if adaptive else ""
            print(f"{elapsed:.1f}s  target {target:.1f}  measured {measured}  "
                  f"RPM {rpm}/{request}{gain}", flush=True)
        if finished:
            return f"Completed {len(TARGETS_CM)} position commands, {HOLD_SECONDS:g} s each."
    return "Stopped by user."


def wait_for_start(port, events, start, closing, rest_check=False):
    port.reset_input_buffer()
    port.write(b"x")
    last_data = began = time.monotonic()
    distance_mode_requested = False
    first = True
    resting = []
    rest_check_start = None
    while not closing.is_set():
        fields = port.readline().split()
        now = time.monotonic()
        # Wait for the board's idle acknowledgement before accepting distance data.
        if not distance_mode_requested and len(fields) == 9 and fields[0] == b"M":
            last_data = now
            if fields[4:7] == [b"0", b"0", b"0"]:
                port.write(b"d")
                distance_mode_requested = True
            elif now - began > 15:
                raise OSError("Fan did not confirm zero RPM and drive before the run.")
        if distance_mode_requested and len(fields) == 9 and fields[0] == b"D":
            _, raw, adc, rpm, requested, duty, mm, _ = map(int, fields[1:])
            events.put((now - began, None, mm / 10 if mm else None, raw, adc, 0, rpm, duty, 0))
            last_data = now
            if first:
                print(f"Live idle plot: ball ADC {raw}, {mm/10:.1f} cm, fan {rpm} RPM", flush=True)
                first = False
            if start.is_set():
                if not rest_check:
                    return True, None
                if requested or duty or not mm:
                    raise OSError("Resting sensor check needs valid distance with the fan off.")
                if rest_check_start is None:
                    rest_check_start = now
                if now - rest_check_start > 15:
                    raise OSError("Fan did not remain at zero RPM for the resting sensor check.")
                if rpm:
                    resting.clear()
                    continue
                resting.append(mm / 10)
                if len(resting) == 75:
                    readings = sorted(resting)
                    print(f"Fan off: median {readings[37]:.1f} cm; central 90% {readings[3]:.1f}–{readings[71]:.1f} cm.", flush=True)
                    if readings[71] - readings[3] > 4:
                        raise OSError("Resting ball readings span over 4 cm. Fan remains off.")
                    return True, readings[71] + 3
        if now - last_data > 1:
            raise OSError("No calibrated demo telemetry. Check the USB port and bench firmware.")
    return False, None


def run_hardware(events, start, cancel, closing, once=False, reset_step_integral=False, motion_feedback=False, adaptive=False,
                 rest_check=False, middle_marks=None):
    project = Path(__file__).resolve().parents[1]
    folder = project / "build/fan_logs"
    try:
        folder.mkdir(parents=True, exist_ok=True)
        with serial.Serial(PORT, 115200, timeout=.10, write_timeout=.25, exclusive=True) as port:
            fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            outcome = "Fan off. Ready to start."
            while not closing.is_set():
                events.put(("idle", outcome))
                ready, floor_limit_cm = wait_for_start(port, events, start, closing, rest_check)
                if not ready:
                    return
                start.clear()
                events.put(("running", ""))
                outcome = "Stopped."
                try:
                    path = folder / datetime.now().strftime("demo_cm_%Y%m%d_%H%M%S_%f.csv")
                    with path.open("x", buffering=1) as log:
                        writer = csv.writer(log)
                        header = ("time_s","target_cm","distance_cm","raw_adc","filtered_adc",
                                  "request_rpm","rpm","duty_per_1000","step_elapsed_s","height_gain_scale")
                        writer.writerow(header + (("physical_led",) if middle_marks is not None else ()))
                        print(f"Log: {path}", flush=True)
                        outcome = run_sequence(port, writer, events, cancel, reset_step_integral,
                                               motion_feedback, adaptive, floor_limit_cm, middle_marks)
                finally:
                    try:
                        stopped = verify_fan_stopped(port.fileno())
                    except (OSError, termios.error) as exc:
                        raise OSError(f"Lost the board during fan stop verification: {exc}. Fan stop unverified.") from exc
                if not stopped["confirmed"]:
                    raise OSError(f"{outcome} Fan stop unverified.")
                outcome += " Fan stop verified."
                print(outcome, flush=True)
                if once:
                    events.put(("finished", outcome))
                    return
                cancel.clear()
    except (OSError, ValueError) as exc:
        print(f"Demo stopped: {exc}", flush=True)
        events.put(("offline", str(exc)))


def observe_ball(events, marks, closing):
    from measure_hover_rpm import receive
    folder = Path(__file__).resolve().parents[1] / "build/fan_logs"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime("ball_led_alignment_%Y%m%d_%H%M%S.csv")
    try:
        with serial.Serial(PORT, 115200, timeout=.1, write_timeout=.25, exclusive=True) as port:
            port.reset_input_buffer()
            if not verify_fan_stopped(port.fileno())["confirmed"]:
                raise OSError("Could not confirm zero fan speed and drive.")
            port.write(b"d")
            window = deque(maxlen=50)
            last_print = -3
            began = time.monotonic()
            with path.open("x", buffering=1) as log:
                writer = csv.writer(log)
                writer.writerow(("time", "physical_led", "raw_adc_median", "raw_adc_min",
                                 "raw_adc_max", "filtered_adc_median", "reported_cm_median"))
                print(f"Alignment captures: {path}", flush=True)
                events.put(("idle", "Hold the ball center at the marked height for one second, then click its button."))
                try:
                    while not closing.is_set():
                        s = receive(port, b"D")
                        if s.rpm or s.duty or s.applied:
                            raise OSError("Expected zero fan speed and drive.")
                        t = time.monotonic() - began
                        window.append(s)
                        cm = s.mm / 10 if s.mm else None
                        events.put((t, None, cm, s.raw, s.adc, 0, 0, 0, 0))
                        if t-last_print>=3:
                            print(f"{t:.1f} s | raw ADC {s.raw} | filtered ADC {s.adc} | measured {cm} cm", flush=True)
                            last_print=t
                        if len(window)==50 and not marks.empty():
                            label = marks.get()
                            raw = [v.raw for v in window]
                            dist = median(v.mm for v in window)/10 if all(v.mm for v in window) else None
                            writer.writerow((datetime.now().isoformat(), label, median(raw), min(raw), max(raw),
                                             median(v.adc for v in window), dist))
                            msg = (f"{label} marked. Median raw ADC {median(raw):g}, "
                                   f"median filtered ADC {median(v.adc for v in window):g}, reported distance {dist} cm.")
                            print(msg, flush=True)
                            events.put(("idle", msg))
                finally:
                    port.write(b"x")
    except (OSError, ValueError, RuntimeError) as exc:
        events.put(("offline", str(exc)))
        print(f"Alignment monitor: {exc}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", action="store_true")
    parser.add_argument("--once", action="store_true", help="Release the board after one run and keep its plot visible.")
    parser.add_argument("--observe-ball", action="store_true", help="Read the ball with the fan off and mark physical LED positions.")
    parser.add_argument("--mark-middle", action="store_true", help="Mark the instant the ball crosses the physical middle LED during a run.")
    parser.add_argument("--rest-check", action="store_true", help="Measure the ball on its support and reject readings below the tube during the run.")
    parser.add_argument("--targets-cm", type=float, nargs="+", default=TARGETS_CM)
    parser.add_argument("--step-seconds", type=float, default=HOLD_SECONDS)
    parser.add_argument("--led-speed-samples", type=int, choices=range(5, 16), default=15,
                        help="Samples for velocity feedback at LED targets with explicit gains.")
    parser.add_argument("--led-hold-trim", action="store_true",
                        help="Use the command's hover speed and retain integral trim through LED crossings.")
    parser.add_argument("--led-pid", type=float, nargs=4, action="append", default=[],
                        metavar=("CM","KP","KI","KD"), help="Use these gains when this LED is commanded.")
    parser.add_argument("--kp", type=float, default=KP)
    parser.add_argument("--ki", type=float, default=KI)
    parser.add_argument("--kd", type=float, default=KD)
    parser.add_argument("--far-kd", type=float, help="Height D gain at 50 cm and farther. Fade to the regular gain at 40 cm.")
    parser.add_argument("--far-tracking", action="store_true", help="Use persistent mean height error and separate hover trims for target commands from 50 to 60 cm.")
    parser.add_argument("--d-notch-hz", type=float, default=D_NOTCH_HZ,
                        help="Attenuate the height D term around this frequency (0 disables).")
    parser.add_argument("--lower-trim-rpm", type=int, default=LOWER_LIFT_TRIM_RPM,
                        help="Extra baseline RPM at 55 cm and farther, tapering to zero at 40 cm.")
    parser.add_argument("--reset-step-integral", action="store_true", help="Clear accumulated height error at each new position command.")
    parser.add_argument("--motion-feedback", action="store_true", help="Use a windowed velocity estimate and unwind integral drive on approach.")
    parser.add_argument("--adaptive", action="store_true", help="Learn local height P and I gains from measured ball motion during each run.")
    parser.add_argument("--range-model", action="store_true", help="Use the measured hover speed and response slope for the current distance.")
    parser.add_argument("--spinup", action="store_true", help="Wait for steady measured fan speed before timing the first position command.")
    parser.add_argument("--command-filter-s", type=float, default=COMMAND_FILTER_S,
                        help="Time constant in seconds for applying a new position command.")
    args = parser.parse_args()
    if not 1 <= args.step_seconds <= 60:
        parser.error("Choose 1–60 seconds per target.")
    HOLD_SECONDS = args.step_seconds
    LED_SPEED_SAMPLES = args.led_speed_samples
    LED_HOLD_TRIM = args.led_hold_trim
    for cm, p, i, d in args.led_pid:
        if cm not in args.targets_cm or not all(math.isfinite(x) and x >= 0 for x in (p,i,d)):
            parser.error("LED gains must be finite, nonnegative and paired with a commanded height.")
        LED_PID[cm] = (p,i,d)
    if args.far_kd is not None and not 0 <= args.far_kd <= args.kd:
        parser.error("Far-height D gain must be between zero and the regular D gain.")
    FAR_KD = args.far_kd
    FAR_TRACKING = args.far_tracking
    RANGE_MODEL = args.range_model
    SPINUP = args.spinup
    if not 0 <= args.d_notch_hz < 2.5:
        parser.error("D notch frequency must be in [0, 2.5) Hz.")
    D_NOTCH_HZ = args.d_notch_hz
    if not 0 <= args.lower_trim_rpm <= MAX_RPM - HOVER_RPM:
        parser.error("Lower-position trim must fit within the fan RPM range.")
    LOWER_LIFT_TRIM_RPM = args.lower_trim_rpm
    if not 0.0 <= args.command_filter_s <= HOLD_SECONDS:
        parser.error("Command filter must be between zero and one step duration.")
    COMMAND_FILTER_S = args.command_filter_s
    if any(not (NEAR_CALIBRATION_LIMIT_CM <= target <= 68.5) for target in args.targets_cm):
        parser.error("Targets must be between 17.5 and 68.5 cm.")
    TARGETS_CM = args.targets_cm
    KP, KI, KD = args.kp, args.ki, args.kd
    print(f"Position PID: P={KP:g}, I={KI:g}, D={KD:g}. Targets (cm): {TARGETS_CM}", flush=True)
    if LED_PID:
        print(f"LED gains (P, I, D): {LED_PID}", flush=True)
    root = tk.Tk()
    events = queue.SimpleQueue()
    start = threading.Event()
    cancel = threading.Event()
    closing = threading.Event()
    if args.start:
        start.set()
    plot = DemoPlot(root, events, start, cancel, len(TARGETS_CM) * HOLD_SECONDS, plot_adc=args.observe_ball)
    if args.observe_ball:
        root.title("Ball Sharp calibration — fan off")
        plot.start.pack_forget()
        plot.stop.pack_forget()
        marks = queue.SimpleQueue()
        for led in ("bottom", "middle", "10 cm above middle", "top"):
            tk.Button(plot.start.master, text=f"Mark {led}", command=lambda name=led: marks.put(name)).pack(side="right")
        worker = threading.Thread(target=observe_ball, args=(events, marks, closing))
    else:
        middle_marks = None
        if args.mark_middle:
            middle_marks = queue.SimpleQueue()
            def mark_middle(event=None):
                middle_marks.put(time.monotonic())
            tk.Button(plot.start.master, text="Ball at middle LED (M)", command=mark_middle).pack(side="right")
            root.bind("<KeyPress-m>", mark_middle)
        worker = threading.Thread(target=run_hardware, args=(events, start, cancel, closing, args.once,
                                  args.reset_step_integral, args.motion_feedback, args.adaptive, args.rest_check, middle_marks))
    worker.start()
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        closing.set()
        cancel.set()
        worker.join()
