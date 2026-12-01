"""Bench height PID: calibrated ball distance -> requested RPM -> MCU fan PID."""
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path
import re
import select
import termios
import time
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
POSITIONS = [('bottom', 3), ('middle', 2), ('top', 1)]
HOLD_SECONDS = 10.0
APPROACH_TIMEOUT = 45.0
CONTROL_INTERVAL = 0.1
# Initial hover estimates from the user's manual trials, bottom to top.
HOVER_CALIBRATION_RPM = [4610, 4224, 4000]
PATTERN = re.compile(rb'Target RPM: (\d+) \| PWM: (\d+)% \| RPM: (\d+) \| Duty /1000: (\d+) \| Ball ADC: (\d+) \| Band: (\d+) \| Time us: (\d+)')


def read_calibration():
    text = (ROOT / 'src/config_sensor.h').read_text()
    values = dict((name, int(value)) for name, value in
                  re.findall(r'^#define\s+(BALL_\w+)\s+(\d+)U?', text, re.M))
    return [(values['BALL_' + name + '_ADC'], values['BALL_' + name + '_DISTANCE_MM'])
            for name in ['BOTTOM', 'MIDDLE', 'TOP']]


def ball_distance(adc, calibration):
    # Same two linear segments used by the firmware's ball calibration.
    first, second = calibration[:2] if adc < calibration[1][0] else calibration[1:]
    return first[1] + (adc - first[0]) * (second[1] - first[1]) / (second[0] - first[0])


class HeightPID:
    def __init__(self, hover=4235, kp=0.8, ki=0.05, kd=0.6, minimum=3500, maximum=4800,
                 rise_rate=0, hover_curve=None, integral_zone=None):
        self.hover = hover
        self.kp, self.ki, self.kd = kp, ki, kd
        self.minimum, self.maximum = minimum, maximum
        self.integral = 0.0
        self.previous_distance = None
        self.velocity = 0.0
        self.p = self.d = 0.0
        self.request = 0
        self.output = float(hover)
        self.rise_rate = rise_rate
        self.hover_curve = sorted(hover_curve) if hover_curve else None
        self.integral_zone = integral_zone

    def update(self, distance, target, dt, fan_running=True):
        if dt <= 0:
            raise ValueError('PID interval must be positive')
        # Sensor is above the ball: a larger distance means the ball is too low.
        error = distance - target
        if self.hover_curve:
            points = self.hover_curve
            self.hover = points[-1][1]
            if distance <= points[0][0]:
                self.hover = points[0][1]
            else:
                for left, right in zip(points, points[1:]):
                    if distance <= right[0]:
                        fraction = (distance - left[0]) / (right[0] - left[0])
                        self.hover = left[1] + fraction * (right[1] - left[1])
                        break
        if self.previous_distance is not None:
            rate = (distance - self.previous_distance) / dt
            alpha = dt / (0.25 + dt)
            self.velocity += alpha * (rate - self.velocity)
        self.previous_distance = distance
        self.p = self.kp * error
        # Falling: distance increases, so D adds RPM. Rising: D removes RPM.
        self.d = self.kd * self.velocity
        candidate = self.integral
        if fan_running and (self.integral_zone is None or abs(error) <= self.integral_zone):
            candidate = max(self.minimum - self.hover,
                            min(self.maximum - self.hover, candidate + self.ki * error * dt))
        upper = self.maximum
        if self.rise_rate > 0:
            upper = min(upper, self.output + self.rise_rate * dt)
        output = self.hover + self.p + candidate + self.d
        # Do not wind up I while the output is limited in the same direction.
        if not ((output >= upper and error > 0) or
                (output <= self.minimum and error < 0)):
            self.integral = candidate
        output = self.hover + self.p + self.integral + self.d
        self.output = max(self.minimum, min(upper, output))
        self.request = round(self.output)
        return self.request


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', choices=['bottom', 'middle', 'top'], default='bottom')
    parser.add_argument('--hover-rpm', type=int, default=4235)
    parser.add_argument('--max-rpm', type=int, default=4800)
    parser.add_argument('--kp', type=float, default=0.8)
    parser.add_argument('--ki', type=float, default=0.05)
    parser.add_argument('--kd', type=float, default=0.6)
    parser.add_argument('--rise-rate', type=float, default=10,
                        help='Maximum increase in requested RPM per second; zero disables limit.')
    parser.add_argument('--approach-seconds', type=float, default=180)
    parser.add_argument('--calibrated-hover', action='store_true',
                        help='Use the measured bottom/middle/top hover estimates as feedforward.')
    parser.add_argument('--integral-zone', type=float, default=None,
                        help='Only accumulate I inside this distance error in millimetres.')
    parser.add_argument('--live-settings', type=Path, default=None,
                        help='JSON file for adjusting the RPM limit and lower-position baseline during a trial.')
    args = parser.parse_args()
    if not 3500 <= args.hover_rpm <= args.max_rpm <= 4800:
        parser.error('Require 3500 <= hover-rpm <= max-rpm <= 4800.')
    if min(args.kp, args.ki, args.kd) < 0:
        parser.error('PID gains must be nonnegative.')
    if args.rise_rate < 0 or not 0 < args.approach_seconds <= 300:
        parser.error('Use a nonnegative rise rate and approach time between 0 and 300 seconds.')
    calibration = read_calibration()
    hover_curve = list(zip([p[1] for p in calibration], HOVER_CALIBRATION_RPM)) if args.calibrated_hover else None
    controller = HeightPID(args.hover_rpm, args.kp, args.ki, args.kd, maximum=args.max_rpm,
                           rise_rate=args.rise_rate, hover_curve=hover_curve,
                           integral_zone=args.integral_zone)
    index = ['bottom', 'middle', 'top'].index(args.start)
    path = ROOT / 'build/fan_logs' / ('height_pid_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    results = []
    outcome = 'interrupted'
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = termios.B115200
        a[6][termios.VMIN] = a[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIFLUSH)
        os.write(fd, b'x'); termios.tcdrain(fd)
        pending = b''
        stage = 'waiting'
        desired = 0
        last_stamp = None
        elapsed = stage_start = arrival = accepted = 0.0
        previous_band = 0
        last_control = last_print = last_send = 0.0
        wall_start = last_data = time.monotonic()
        rpm_samples = []
        settings_stamp = None
        print('Recording: ' + str(path.with_suffix('.csv')), flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer = csv.writer(f)
            writer.writerow(['elapsed_s', 'position', 'stage', 'target_mm', 'distance_mm',
                             'ball_adc', 'band', 'requested_rpm', 'reported_target_rpm', 'rpm',
                             'duty', 'p_rpm', 'i_rpm', 'd_rpm', 'hold_accepted_s', 'hover_feedforward_rpm'])
            total_timeout = 15 + (len(POSITIONS) - index) * (args.approach_seconds + HOLD_SECONDS)
            while time.monotonic() - wall_start < total_timeout:
                wall = time.monotonic()
                if args.live_settings and args.live_settings.exists():
                    stamp = args.live_settings.stat().st_mtime_ns
                    if stamp != settings_stamp:
                        settings = json.loads(args.live_settings.read_text())
                        maximum = float(settings.get('max_rpm', controller.maximum))
                        bottom = float(settings.get('bottom_rpm', HOVER_CALIBRATION_RPM[0]))
                        if not 3500 <= bottom <= maximum <= 4800:
                            raise ValueError('Live RPM settings must satisfy 3500 <= bottom <= maximum <= 4800')
                        controller.maximum = maximum
                        if controller.hover_curve:
                            controller.hover_curve[-1] = (controller.hover_curve[-1][0], bottom)
                        settings_stamp = stamp
                        print('Live settings: ' + json.dumps(settings), flush=True)
                if stage != 'waiting' and wall - last_send >= 0.2:
                    os.write(fd, ('r%d\n' % desired).encode()); termios.tcdrain(fd)
                    last_send = wall
                if not select.select([fd], [], [], 0.05)[0]:
                    if wall - last_data > 0.8:
                        outcome = 'telemetry timeout'
                        break
                    continue
                pending += os.read(fd, 8192)
                readings = []
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    match = PATTERN.search(line)
                    if match:
                        readings.append(tuple(map(int, match.groups())))
                if not readings:
                    continue
                last_data = wall
                target_rpm, pct, rpm, duty, adc, band, stamp = readings[-1]
                dt = 0 if last_stamp is None else ((stamp - last_stamp) & 0xFFFFFFFF) / 1e6
                last_stamp = stamp
                if dt > 0.5:
                    if stage == 'waiting':
                        dt = 0.0  # Discard stale USB telemetry before starting.
                    else:
                        outcome = 'sensor timing gap'
                        break
                elapsed += dt
                name, target_band = POSITIONS[index]
                target = calibration[index][1]
                distance = ball_distance(adc, calibration)
                if stage == 'waiting':
                    if wall - wall_start >= 3 and target_rpm == 0 and rpm == 0 and adc < 1700:
                        stage = 'approach'
                        stage_start = last_control = elapsed
                        desired = controller.update(distance, target, CONTROL_INTERVAL, False)
                        print('Height PID active: ' + name + '.', flush=True)
                    elif wall - wall_start > 12:
                        outcome = 'ball or fan did not return to rest'
                        break
                else:
                    if adc < 500 or adc >= 3150:
                        outcome = 'position limit: ADC %d' % adc
                        break
                    if elapsed - last_control >= CONTROL_INTERVAL:
                        desired = controller.update(distance, target, elapsed - last_control, rpm > 0)
                        last_control = elapsed
                    if stage == 'approach':
                        arrival = arrival + dt if band == target_band else 0.0
                        if arrival >= 0.5:
                            stage = 'hold'
                            stage_start = elapsed
                            accepted = 0.0
                            rpm_samples = []
                            print('Holding ' + name + ' for 10 seconds; same PID remains active.', flush=True)
                        elif elapsed - stage_start > args.approach_seconds:
                            outcome = name + ' approach timeout'
                            break
                    elif stage == 'hold':
                        remaining = max(0.0, HOLD_SECONDS - (elapsed - stage_start - dt))
                        if previous_band == target_band:
                            accepted += min(dt, remaining)
                        if band == target_band:
                            rpm_samples.append(rpm)
                        if elapsed - stage_start >= HOLD_SECONDS:
                            result = {'position': name, 'hold_seconds': HOLD_SECONDS,
                                      'in_band_percent': round(100 * accepted / HOLD_SECONDS, 1),
                                      'mean_rpm_in_band': round(sum(rpm_samples)/len(rpm_samples)) if rpm_samples else None}
                            results.append(result)
                            print('RESULT: ' + json.dumps(result), flush=True)
                            if index == len(POSITIONS) - 1:
                                outcome = 'sequence complete'
                                break
                            index += 1
                            stage = 'approach'
                            stage_start = elapsed
                            arrival = accepted = 0.0
                previous_band = band
                writer.writerow([round(elapsed, 3), name, stage, target, round(distance, 2), adc, band,
                                 desired, target_rpm, rpm, duty, round(controller.p, 2),
                                 round(controller.integral, 2), round(controller.d, 2), round(accepted, 3), round(controller.hover, 2)])
                f.flush()
                if wall - last_print >= 1:
                    print('%s %s | ADC %d | Distance %.1f -> %.1f cm | RPM %d -> %d | In band %.1fs' %
                          (name, stage, adc, distance / 10, target / 10, rpm, desired, accepted), flush=True)
                    last_print = wall
            else:
                outcome = 'overall timeout'
    except OSError as error:
        outcome = 'serial connection error: ' + str(error)
    except KeyboardInterrupt:
        outcome = 'stopped by user'
    finally:
        try:
            os.write(fd, b'x'); termios.tcdrain(fd)
        except OSError:
            print('Stop command could not reach board; command timeout should stop fan.', flush=True)
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except OSError:
            pass
        os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome': outcome, 'settings': vars(args),
                                                        'results': results}, indent=2, default=str) + '\n')
        print('Stopped. ' + outcome + '. Serial port released.', flush=True)


if __name__ == '__main__':
    run()
