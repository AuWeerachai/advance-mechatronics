# Host-only bench test. The MCU still runs ball_fan_test.c.
import csv
import fcntl
import os
from pathlib import Path
import re
import select
import sys
import termios
import time
from collections import deque
from datetime import datetime

TARGETS = {'bottom': (1950, 3, 2500), 'middle': (2380, 2, 3100), 'top': (2850, 1, 3150)}
HOVER_RPM = 4050
KP = 0.2
KD = 0.5
KI = 0.02
MIN_RPM = 2840
MAX_RPM = 4440
CONTROL_SECONDS = 0.1
TIMEOUT_SECONDS = 30
name = sys.argv[1] if len(sys.argv) > 1 else 'bottom'
center, band_required, ceiling_adc = TARGETS[name]
root = Path(__file__).resolve().parents[1]
outdir = root / 'build/fan_logs'
outdir.mkdir(parents=True, exist_ok=True)
path = outdir / ('hold_' + name + '_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
pattern = re.compile(rb'Target RPM: (\d+) \| PWM: (\d+)% \| RPM: (\d+) \| Duty /1000: (\d+) \| Ball ADC: (\d+) \| Band: (\d+) \| Time us: (\d+)')
fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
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
    started = None
    wall_start = time.monotonic()
    last_data = wall_start
    last_print = 0
    last_control = None
    last_stamp = None
    previous_band = 0
    pending_target = None
    pending_since = wall_start
    history = deque()
    score = deque()
    integral = 0.0
    lifting = True
    pending = b''
    print('Recording: ' + str(path), flush=True)
    with path.open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['time_us', 'target_rpm', 'rpm', 'duty', 'ball_adc', 'band', 'position_target_adc'])
        while time.monotonic() - wall_start < TIMEOUT_SECONDS + 15:
            if not select.select([fd], [], [], 0.1)[0]:
                if time.monotonic() - last_data > 1:
                    raise RuntimeError('Telemetry stopped; stopping fan')
                continue
            pending += os.read(fd, 8192)
            readings = []
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                match = pattern.search(line)
                if match:
                    readings.append(tuple(map(int, match.groups())))
            if not readings:
                continue
            last_data = time.monotonic()
            for target, pct, rpm, duty, adc, band, stamp in readings:
                writer.writerow([stamp, target, rpm, duty, adc, band, center])
            f.flush()
            target, pct, rpm, duty, adc, band, stamp = readings[-1]
            # Use the newest reading only; do not command from queued old serial lines.
            if started is None:
                if last_data - wall_start >= 3 and target == 0 and rpm == 0:
                    if adc >= 1700:
                        raise RuntimeError('Ball has not returned to bottom; stopping')
                    os.write(fd, b'7'); termios.tcdrain(fd)
                    pending_target = 4480
                    pending_since = last_data
                    started = stamp
                    last_control = stamp
                    last_stamp = stamp
                    print('Starting automatic ' + name + ' hold.', flush=True)
                continue
            elapsed = ((stamp - started) & 0xFFFFFFFF) / 1e6
            dt = ((stamp - last_stamp) & 0xFFFFFFFF) / 1e6
            last_stamp = stamp
            if dt > 0.5:
                raise RuntimeError('Ball sample gap; stopping')
            if adc < 500 or adc >= ceiling_adc:
                print('Position limit reached: ADC %d; stopping.' % adc, flush=True)
                break
            if lifting and adc >= 1500:
                lifting = False
                print("Lift complete; lower hover estimate active.", flush=True)
            history.append((elapsed, adc))
            while len(history) > 2 and elapsed - history[0][0] > 0.15:
                history.popleft()
            velocity = 0.0
            if len(history) >= 2 and elapsed > history[0][0]:
                velocity = (adc - history[0][1]) / (elapsed - history[0][0])
            velocity = max(-1500, min(1500, velocity))
            score.append((elapsed, dt if previous_band == band_required else 0))
            previous_band = band
            while score and elapsed - score[0][0] > 4:
                score.popleft()
            accepted = sum(s[1] for s in score)
            if last_data - last_print >= 1:
                print('%.1fs | ADC %d | Band %d | RPM %d -> %d | Accepted %.2f/4s' % (elapsed, adc, band, rpm, target, accepted), flush=True)
                last_print = last_data
            if elapsed >= 4 and accepted >= 3.2 and band == band_required:
                print('PASS: at least 3.2 of the latest 4 seconds in the ' + name + ' band.', flush=True)
                break
            if elapsed >= TIMEOUT_SECONDS:
                print('TIMEOUT: hold criterion not met.', flush=True)
                break
            if pending_target is not None:
                if target == pending_target:
                    pending_target = None
                elif last_data - pending_since > 1:
                    raise RuntimeError('RPM command not acknowledged; stopping')
            control_dt = ((stamp - last_control) & 0xFFFFFFFF) / 1e6
            if not lifting and pending_target is None and control_dt >= CONTROL_SECONDS:
                last_control = stamp
                error = center - adc
                proposal = integral
                if abs(error) <= 200 and abs(velocity) <= 150:
                    proposal = max(-150, min(150, integral + KI * error * control_dt))
                wanted = HOVER_RPM + KP * error - KD * max(0, velocity) + proposal
                if MIN_RPM < wanted < MAX_RPM:
                    integral = proposal
                # Above the target, do not let a noisy falling reading command extra lift.
                if adc > center + 100:
                    wanted = min(wanted, HOVER_RPM - 100)
                wanted = max(MIN_RPM, min(MAX_RPM, wanted))
                wanted = int(round((wanted - 40) / 100)) * 100 + 40
                steps = (wanted - target) // 100
                if steps:
                    os.write(fd, (b'+' if steps > 0 else b'-') * abs(steps))
                    termios.tcdrain(fd)
                    pending_target = wanted
                    pending_since = last_data
finally:
    os.write(fd, b'x'); termios.tcdrain(fd)
    fcntl.ioctl(fd, termios.TIOCNXCL); os.close(fd)
    print('Fan stop commanded; serial port released.', flush=True)
