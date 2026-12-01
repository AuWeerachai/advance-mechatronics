"""Measure one RPM-request burst and its ball-sensor response; no height PID."""
import argparse
import csv
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import select
import termios
import time

PATTERN = re.compile(rb'Target RPM: (\d+) \| PWM: (\d+)% \| RPM: (\d+) \| Duty /1000: (\d+) \| Ball ADC: (\d+) \| Band: (\d+) \| Time us: (\d+)')
ADC_CUTOFF = 3000


def should_cutoff(adc, threshold=ADC_CUTOFF):
    return adc > threshold


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-rpm', type=int, default=4000)
    parser.add_argument('--burst-rpm', type=int, default=5200)
    parser.add_argument('--burst-seconds', type=float, default=1.0)
    parser.add_argument('--observe-seconds', type=float, default=20.0)
    parser.add_argument('--cutoff-adc', type=int, default=ADC_CUTOFF)
    args = parser.parse_args()
    if not 600 <= args.baseline_rpm < args.burst_rpm <= 6400:
        parser.error('Require 600 <= baseline < burst <= 6400 RPM')
    if not 0 < args.burst_seconds <= 3 or not 0 < args.observe_seconds <= 60:
        parser.error('Burst must be 0–3 seconds; observation must be 0–60 seconds')
    if not 2500 <= args.cutoff_adc <= 3200:
        parser.error('Cutoff must be between 2500 and the top-band upper edge of 3200 ADC')
    folder = Path(__file__).resolve().parents[1] / 'build/fan_logs'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / ('ball_burst_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    result = {'settings': vars(args), 'cutoff_adc': args.cutoff_adc, 'outcome': 'interrupted'}
    phase = 'rest'
    requested = 0
    pending = b''
    started = last_data = last_send = time.monotonic()
    phase_start = started
    stable_since = burst_start = None
    last_print = 0
    last_stamp = None
    elapsed = 0.0
    samples = []

    def send(rpm):
        os.write(fd, ('r%d\n' % rpm).encode() if rpm else b'x')

    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = termios.B115200
        a[6][termios.VMIN] = a[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIFLUSH)
        send(0)
        print('Recording: ' + str(path.with_suffix('.csv')), flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer = csv.writer(f)
            writer.writerow(['elapsed_s', 'wall_s', 'phase', 'request_rpm', 'board_target_rpm',
                             'measured_rpm', 'duty', 'ball_adc', 'band'])
            while True:
                now = time.monotonic()
                # Bound burst duration by host time, even if telemetry stops.
                if phase == 'burst' and now - burst_start >= args.burst_seconds:
                    phase = 'response'
                    phase_start = now
                    requested = args.baseline_rpm
                    send(requested)
                    last_send = now
                    result['burst_command_duration_s'] = round(now - burst_start, 3)
                    print('Burst ended; returned to %d RPM.' % requested, flush=True)
                if now - last_data > 0.8:
                    result['outcome'] = 'telemetry timeout'
                    break
                if phase == 'response' and now - phase_start >= args.observe_seconds:
                    result['outcome'] = 'observation complete'
                    break
                if phase in ['rest', 'baseline'] and now - phase_start > 20:
                    result['outcome'] = phase + ' timeout'
                    break
                if requested and now - last_send >= 0.2:
                    send(requested)
                    last_send = now
                if not select.select([fd], [], [], 0.02)[0]:
                    continue
                data = os.read(fd, 8192)
                if not data:
                    continue
                pending += data
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    match = PATTERN.search(line)
                    if not match:
                        continue
                    target, percent, rpm, duty, adc, band, stamp = map(int, match.groups())
                    last_data = now
                    dt = 0 if last_stamp is None else ((stamp-last_stamp) & 0xFFFFFFFF) / 1e6
                    last_stamp = stamp
                    if dt > 0.5:
                        if phase == 'rest':
                            dt = 0
                        else:
                            result['outcome'] = 'sensor timing gap'
                            return
                    elapsed += dt
                    row = [round(elapsed, 4), round(now-started, 4), phase, requested, target, rpm, duty, adc, band]
                    writer.writerow(row)
                    samples.append(row)
                    if phase != 'rest' and should_cutoff(adc, args.cutoff_adc):
                        send(0)
                        result['outcome'] = 'ADC cutoff reached'
                        result['cutoff_sample'] = {'elapsed_s': round(elapsed, 4), 'adc': adc, 'rpm': rpm}
                        print('ADC %d exceeded %d: stop sent; measurement ended.' % (adc, args.cutoff_adc), flush=True)
                        return
                    if phase == 'rest' and now-started >= 3 and rpm == 0 and target == 0 and adc < 1700:
                        phase = 'baseline'
                        phase_start = now
                        requested = args.baseline_rpm
                        send(requested)
                        last_send = now
                        print('Establishing %d RPM baseline.' % requested, flush=True)
                    elif phase == 'baseline':
                        if target == requested and abs(rpm-requested) <= 120:
                            if stable_since is None:
                                stable_since = now
                            if now-stable_since >= 1.0:
                                phase = 'burst'
                                burst_start = phase_start = now
                                result['baseline_adc'] = adc
                                result['burst_start_elapsed_s'] = round(elapsed, 4)
                                requested = args.burst_rpm
                                send(requested)
                                last_send = now
                                print('BURST: %d RPM for %.2f s.' % (requested, args.burst_seconds), flush=True)
                        else:
                            stable_since = None
                    if now-last_print >= 0.5:
                        print('%s | request %d | measured %d RPM | ADC %d' % (phase, requested, rpm, adc), flush=True)
                        last_print = now
                f.flush()
    except KeyboardInterrupt:
        result['outcome'] = 'stopped by user'
    except OSError as error:
        result['outcome'] = 'serial error: ' + str(error)
    finally:
        try:
            send(0)
        except OSError:
            print('Stop could not reach board; firmware command timeout should stop fan.', flush=True)
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except OSError:
            pass
        os.close(fd)
        after = [r for r in samples if r[2] in ['burst', 'response']]
        if after:
            result['peak_adc'] = max(r[7] for r in after)
            result['peak_measured_rpm'] = max(r[5] for r in after)
        path.with_suffix('.json').write_text(json.dumps(result, indent=2)+'\n')
        print('Stopped. ' + result['outcome'] + '. Serial port released.', flush=True)


if __name__ == '__main__':
    run()
