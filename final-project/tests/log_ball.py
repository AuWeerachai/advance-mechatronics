#!/usr/bin/env python3
"""Record target-led-test CSV, restore normal serial output, and plot measurements."""
import argparse
import csv
import datetime
import fcntl
import os
from pathlib import Path
import select
import termios
import time

parser = argparse.ArgumentParser()
parser.add_argument('--port', default='/dev/ttyACM0')
parser.add_argument('--seconds', type=float, default=45)
args = parser.parse_args()
folder = Path(__file__).resolve().parents[1] / 'build' / 'ball_logs'
folder.mkdir(parents=True, exist_ok=True)
stem = folder / datetime.datetime.now().strftime('bottom_to_top_%Y%m%d_%H%M%S')
rows = []
fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    fcntl.ioctl(fd, termios.TIOCEXCL)
    settings = termios.tcgetattr(fd)
    settings[0] = settings[1] = settings[3] = 0
    settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    settings[4] = settings[5] = termios.B115200
    settings[6][termios.VMIN] = settings[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, b't')
    buffer = b''
    deadline = time.monotonic() + 5
    start_stamp = None
    with stem.with_suffix('.csv').open('w', newline='') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['time_s', 'mcu_time_us', 'adc', 'top', 'middle', 'bottom', 'filtered_adc'])
        while time.monotonic() < deadline:
            if not select.select([fd], [], [], 0.2)[0]:
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                raise OSError('Serial port disconnected')
            buffer += chunk
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                parts = line.strip().split(b',')
                if len(parts) != 7 or parts[0] != b'B':
                    continue
                try:
                    stamp, adc, top, middle, bottom, filtered = map(int, parts[1:])
                except ValueError:
                    continue
                if not 0 <= adc <= 4095 or any(v not in (0, 1) for v in (top, middle, bottom)):
                    continue
                if start_stamp is None:
                    start_stamp = stamp
                    deadline = time.monotonic() + args.seconds
                    print(f'RECORDING STARTED: {args.seconds:g} seconds; move bottom to top now.', flush=True)
                    print(f'CSV: {stem.with_suffix(".csv")}', flush=True)
                row = [((stamp-start_stamp) % (2**32))/1000000, stamp, adc, top, middle, bottom, filtered]
                rows.append(row)
                writer.writerow(row)
            file.flush()
finally:
    try:
        os.write(fd, b'v')
        termios.tcdrain(fd)
    finally:
        fcntl.ioctl(fd, termios.TIOCNXCL)
        os.close(fd)

if not rows:
    raise SystemExit('No logging samples received. Check firmware and serial connection.')
print(f'Recording complete: {len(rows)} samples; port released.', flush=True)
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

t = [r[0] for r in rows]
adc = [r[2] for r in rows]
fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True, constrained_layout=True)
for low, high, color, name in [(1700,2100,'#3986d7','Bottom'), (2250,2450,'#239b56','Middle'), (2500,3200,'#d89b25','Top')]:
    axes[0].axhspan(low, high, color=color, alpha=.15, label=f'{name}: {low}-{high}')
axes[0].plot(t, adc, color='#202020', lw=.8, label='Measured raw ADC')
axes[0].plot(t, [r[6] for r in rows], color='#bf3b46', lw=1.2, label='Filtered ADC')
axes[0].set_ylabel('ADC counts')
axes[0].legend(loc='upper left', ncol=2)
for index, color, name in [(3,'#d89b25','Top'),(4,'#239b56','Middle'),(5,'#3986d7','Bottom')]:
    offset = (5-index)*1.5
    axes[1].step(t, [r[index]+offset for r in rows], where='post', color=color, label=name)
axes[1].set_yticks([0,1,1.5,2.5,3,4], ['Bottom OFF','Bottom ON','Middle OFF','Middle ON','Top OFF','Top ON'])
axes[1].set_xlabel('Time since recording started (s)')
for ax in axes:
    ax.grid(alpha=.2)
    ax.set_xlim(t[0], t[-1])
fig.suptitle('Ball movement: raw SHARP ADC and filtered target LEDs\n5-reading trimmed average + 3-reading confirmation; 10 ms sampling; no hysteresis')
fig.savefig(stem.with_suffix('.png'), dpi=160)
fig.savefig(stem.with_suffix('.pdf'))
plt.close(fig)
gaps = [b-a for a,b in zip(t,t[1:])]
print(f'ADC min/max: {min(adc)}/{max(adc)}; maximum sample gap: {max(gaps, default=0)*1000:.1f} ms')
print(f'PLOT: {stem.with_suffix(".png")}', flush=True)
