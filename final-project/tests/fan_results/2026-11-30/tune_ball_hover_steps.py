"""Host bench script: bottom -> middle -> top, 10 seconds per hold trial.
Requires ball_fan_test.bin with the r<RPM>\n command. No firmware library is used.
"""
import csv
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import select
import termios
import time
from datetime import datetime

POSITIONS = [('bottom', 1950, 3), ('middle', 2380, 2), ('top', 2850, 1)]
HOLD_SECONDS = 10.0
APPROACH_TIMEOUT = 45.0
LIFT_RPM = 4480
LIFT_ADC = 1450
INITIAL_HOVER_RPM = 4100.0
MIN_RPM, MAX_RPM = 3500, 4500
KP, KD_UP, KD_DOWN, KI = 0.2, 0.2, 0.0, 0.03
REFERENCE_ADC_PER_SECOND = 80.0
PATTERN = re.compile(rb'Target RPM: (\d+) \| PWM: (\d+)% \| RPM: (\d+) \| Duty /1000: (\d+) \| Ball ADC: (\d+) \| Band: (\d+) \| Time us: (\d+)')


class HoverController:
    def __init__(self, adc, hover=INITIAL_HOVER_RPM, maximum=MAX_RPM):
        self.hover = hover
        self.maximum = maximum
        self.reference = float(adc)
        self.previous_adc = adc
        self.velocity = 0.0
        self.holding = False

    def hold_at(self, target):
        # Stop moving the reference once the ball arrives. Preserve the RPM
        # correction when switching from the approach ramp to a fixed target.
        self.hover += KP * (self.reference - target)
        self.hover = max(3800, min(self.maximum, self.hover))
        self.reference = float(target)
        self.holding = True

    def update(self, adc, target, dt):
        self.reference = min(target, self.reference + REFERENCE_ADC_PER_SECOND * dt)
        slope = max(-1500.0, min(1500.0, (adc - self.previous_adc) / dt))
        self.previous_adc = adc
        self.velocity = 0.8 * self.velocity + 0.2 * slope
        error = self.reference - adc
        # Learn the holding speed only when the ball is moving slowly.
        if abs(self.velocity) < 150:
            self.hover += KI * max(-200, min(200, error)) * dt
            self.hover = max(3800, min(self.maximum, self.hover))
        damping = KD_UP * self.velocity if self.velocity >= 0 else max(-100, KD_DOWN * self.velocity)
        wanted = self.hover + KP * error - damping
        if self.holding:
            wanted = max(self.hover - 180, min(self.hover + 180, wanted))
        return round(max(MIN_RPM, min(self.maximum, wanted)))


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', choices=['bottom', 'middle', 'top'], default='bottom')
    parser.add_argument('--hover-rpm', type=int, default=int(INITIAL_HOVER_RPM))
    parser.add_argument('--max-rpm', type=int, default=MAX_RPM)
    parser.add_argument('--lift-adc', type=int, default=LIFT_ADC)
    parser.add_argument('--lift-rpm', type=int, default=LIFT_RPM)
    parser.add_argument('--rise-rpm', type=int, default=0,
                        help='Use a separate rising speed until the target band is reached.')
    parser.add_argument('--brake-adc', type=int, default=0,
                        help='Reduce to hover before reaching the target band.')
    args = parser.parse_args()
    if not MIN_RPM <= args.hover_rpm <= args.max_rpm <= 4800:
        parser.error('Require 3500 <= hover-rpm <= max-rpm <= 4800 for this bench test.')
    if not 1400 <= args.lift_adc <= 2100:
        parser.error('lift-adc must be between 1400 and 2100.')
    if not 3500 <= args.lift_rpm <= 4800:
        parser.error('lift-rpm must be between 3500 and 4800.')
    if args.rise_rpm and not args.hover_rpm < args.rise_rpm <= args.max_rpm:
        parser.error('rise-rpm must exceed hover-rpm and not exceed max-rpm.')
    if args.brake_adc and not args.lift_adc <= args.brake_adc <= 3000:
        parser.error('brake-adc must be between lift-adc and 3000.')
    root = Path(__file__).resolve().parents[1]
    outdir = root / 'build/fan_logs'
    outdir.mkdir(parents=True, exist_ok=True)
    path = outdir / ('hover_sequence_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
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
        index = ['bottom', 'middle', 'top'].index(args.start)
        desired = 0
        controller = None
        last_stamp = None
        elapsed = 0.0
        stage_start = 0.0
        arrival = 0.0
        accepted = 0.0
        previous_band = 0
        last_control = 0.0
        last_print = 0.0
        wall_start = time.monotonic()
        last_data = wall_start
        last_send = 0.0
        rpm_samples = []
        brake_until = 0.0
        print('Recording: ' + str(path.with_suffix('.csv')), flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer = csv.writer(f)
            writer.writerow(['elapsed_s', 'position', 'stage', 'adc_target', 'adc_reference',
                             'ball_adc', 'band', 'requested_rpm', 'reported_target_rpm', 'rpm',
                             'duty', 'hover_estimate_rpm', 'hold_accepted_s'])
            while time.monotonic() - wall_start < 180:
                wall = time.monotonic()
                # Heartbeat: MCU stops if these exact-RPM commands cease for 1 second.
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
                        # Opening the USB port can deliver old buffered telemetry.
                        dt = 0.0
                    else:
                        outcome = 'sensor timing gap'
                        break
                elapsed += dt
                name, center, target_band = POSITIONS[index]
                if stage == 'waiting':
                    if wall - wall_start >= 3 and target_rpm == 0 and rpm == 0 and adc < 1700:
                        desired = args.lift_rpm
                        stage = 'lift'
                        stage_start = elapsed
                        print('Initial lift; then ' + ', '.join(p[0] for p in POSITIONS[index:]) + '.', flush=True)
                    elif wall - wall_start > 12:
                        outcome = 'ball or fan did not return to rest'
                        break
                else:
                    if adc < 500 or adc >= 3150:
                        outcome = 'position limit: ADC %d' % adc
                        break
                    if stage == 'lift':
                        if adc >= args.lift_adc:
                            controller = HoverController(adc, args.hover_rpm, args.max_rpm)
                            stage = 'approach'
                            stage_start = elapsed
                            last_control = elapsed
                            desired = args.rise_rpm or round(controller.hover)
                        elif elapsed - stage_start > 15:
                            outcome = 'lift timeout'
                            break
                    elif controller is not None:
                        if elapsed - last_control >= 0.1:
                            if args.rise_rpm and stage == 'approach' and not controller.holding:
                                desired = args.rise_rpm
                                lower_edge = args.brake_adc or {1: 2500, 2: 2250, 3: 1700}[target_band]
                                if adc >= lower_edge:
                                    controller.reference = float(center)
                                    controller.hover = float(args.hover_rpm)
                                    controller.previous_adc = adc
                                    controller.holding = True
                                    desired = args.hover_rpm
                                    brake_until = elapsed + 0.7
                                    print('Reduce from rise speed to hover speed.', flush=True)
                            elif elapsed < brake_until:
                                desired = args.hover_rpm
                            else:
                                desired = controller.update(adc, center, elapsed - last_control)
                            last_control = elapsed
                        if stage == 'approach':
                            arrival = arrival + dt if band == target_band else 0.0
                            if arrival >= 0.5:
                                controller.hold_at(center)
                                stage = 'hold'
                                stage_start = elapsed
                                accepted = 0.0
                                rpm_samples = []
                                print('Holding ' + name + ' for 10 seconds.', flush=True)
                            elif elapsed - stage_start > APPROACH_TIMEOUT:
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
                                          'mean_rpm_in_band': round(sum(rpm_samples)/len(rpm_samples)) if rpm_samples else None,
                                          'hover_estimate_rpm': round(controller.hover)}
                                results.append(result)
                                print('RESULT: ' + json.dumps(result), flush=True)
                                index += 1
                                if index == len(POSITIONS):
                                    outcome = 'sequence complete'
                                    break
                                stage = 'approach'
                                stage_start = elapsed
                                arrival = accepted = 0.0
                                controller.reference = float(adc)
                                controller.holding = False
                previous_band = band
                writer.writerow([round(elapsed, 3), name, stage, center,
                                 round(controller.reference, 1) if controller else '', adc, band,
                                 desired, target_rpm, rpm, duty,
                                 round(controller.hover, 1) if controller else '', round(accepted, 3)])
                f.flush()
                if wall - last_print >= 1:
                    print('%s %s | ADC %d | RPM %d -> %d | In band %.1fs' % (name, stage, adc, rpm, desired, accepted), flush=True)
                    last_print = wall
            else:
                outcome = 'overall timeout'
    except OSError as error:
        outcome = 'serial connection error: ' + str(error)
    finally:
        try:
            os.write(fd, b'x'); termios.tcdrain(fd)
        except OSError:
            print('Stop command could not reach the board; command timeout should stop the fan.', flush=True)
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except OSError:
            pass
        os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome': outcome, 'results': results}, indent=2) + '\n')
        print('Stopped. ' + outcome + '. Serial port released.', flush=True)


if __name__ == '__main__':
    run()
