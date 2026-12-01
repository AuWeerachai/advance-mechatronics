"""Manual fan RPM panel. Uses the existing r<RPM> command and stop watchdog."""
import csv
from datetime import datetime
import fcntl
import os
from pathlib import Path
import re
import termios
import time
import tkinter as tk
from tkinter import ttk

PATTERN = re.compile(rb'Target RPM: (\d+) \| PWM: (\d+)% \| RPM: (\d+) \| Duty /1000: (\d+) \| Ball ADC: (\d+) \| Band: (\d+)')
MAX_RPM = 6400


class FanPanel:
    def __init__(self, root):
        self.root = root
        self.fd = None
        self.request = 0
        self.pending = b''
        self.last_data = self.last_send = time.monotonic()
        self.started = time.monotonic()
        folder = Path(__file__).resolve().parents[1] / 'build/fan_logs'
        folder.mkdir(parents=True, exist_ok=True)
        self.log = (folder / ('manual_rpm_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')).open('w')
        self.writer = csv.writer(self.log)
        self.writer.writerow(['elapsed_s', 'requested_rpm', 'board_target_rpm', 'measured_rpm', 'duty', 'ball_adc', 'band'])
        root.title('Fan — Manual RPM Control')
        root.geometry('660x470')
        root.minsize(620, 440)
        frame = ttk.Frame(root, padding=22)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='Manual fan RPM', font=('Sans', 22, 'bold')).pack(anchor='w')
        ttk.Label(frame, text='You choose the RPM. No automatic ball-height adjustment.').pack(anchor='w', pady=(4, 16))
        self.command_text = tk.StringVar(value='Requested: 0 RPM')
        self.rpm_text = tk.StringVar(value='Measured: — RPM')
        self.sensor_text = tk.StringVar(value='Ball ADC: —     Band: —')
        ttk.Label(frame, textvariable=self.command_text, font=('Sans', 20, 'bold')).pack(anchor='w')
        ttk.Label(frame, textvariable=self.rpm_text, font=('Sans', 20)).pack(anchor='w', pady=5)
        ttk.Label(frame, textvariable=self.sensor_text, font=('Sans', 13)).pack(anchor='w', pady=(0, 16))
        entryrow = ttk.Frame(frame)
        entryrow.pack(fill='x')
        ttk.Label(entryrow, text='Set RPM:').pack(side='left')
        self.entry = tk.StringVar(value='4400')
        field = ttk.Entry(entryrow, textvariable=self.entry, width=10, font=('Sans', 16))
        field.pack(side='left', padx=10)
        field.bind('<Return>', lambda event: self.apply())
        ttk.Button(entryrow, text='Apply RPM', command=self.apply).pack(side='left')
        buttons = ttk.Frame(frame)
        buttons.pack(fill='x', pady=18)
        for delta in [-100, -50, -10, 10, 50, 100]:
            ttk.Button(buttons, text='%+d RPM' % delta, command=lambda d=delta: self.change(d)).pack(side='left', expand=True, fill='x', padx=2)
        tk.Button(frame, text='STOP FAN  (Esc)', command=self.stop, bg='#b71c1c', fg='white', activebackground='#8a1515', activeforeground='white', font=('Sans', 18, 'bold'), height=2).pack(fill='x')
        self.status = tk.StringVar(value='Connecting…')
        bottom = ttk.Frame(frame)
        bottom.pack(fill='x', pady=(12, 0))
        ttk.Label(bottom, textvariable=self.status).pack(side='left')
        ttk.Button(bottom, text='Reconnect', command=self.connect).pack(side='right')
        root.bind('<Escape>', lambda event: self.stop())
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.connect()
        root.after(20, self.poll)
        root.lift()

    def connect(self):
        self.disconnect()
        try:
            self.fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            a = termios.tcgetattr(self.fd)
            a[0] = a[1] = a[3] = 0
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B115200
            a[6][termios.VMIN] = a[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            os.write(self.fd, b'x')
            self.pending = b''
            self.last_data = self.last_send = time.monotonic()
            self.status.set('Connected — fan stopped')
        except OSError as error:
            self.disconnect()
            self.status.set('Connection failed: ' + str(error))

    def disconnect(self):
        if self.fd is not None:
            try:
                os.write(self.fd, b'x')
            except OSError:
                pass
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None
        self.request = 0
        if hasattr(self, 'command_text'):
            self.command_text.set('Requested: 0 RPM')

    def send(self):
        if self.fd is None:
            self.status.set('Disconnected — press Reconnect')
            return
        try:
            command = ('r%d\n' % self.request).encode() if self.request else b'x'
            os.write(self.fd, command)
            self.last_send = time.monotonic()
        except OSError as error:
            self.disconnect()
            self.status.set('USB connection lost: ' + str(error))

    def set_rpm(self, rpm):
        if self.fd is None:
            self.status.set('Disconnected — press Reconnect')
            return
        if time.monotonic() - self.last_data > 1.5:
            self.status.set('No live telemetry — press Reconnect')
            return
        self.request = max(0, min(MAX_RPM, rpm))
        if 0 < self.request < 600:
            self.request = 600
        self.command_text.set('Requested: %d RPM' % self.request)
        self.entry.set(str(self.request))
        self.status.set('Manual control active' if self.request else 'Fan stopped')
        self.send()

    def apply(self):
        try:
            rpm = int(self.entry.get())
        except ValueError:
            self.status.set('Enter a whole number from 0 to 6400')
            return
        self.set_rpm(rpm)

    def change(self, delta):
        self.set_rpm(self.request + delta)

    def stop(self):
        self.request = 0
        self.command_text.set('Requested: 0 RPM')
        self.status.set('Fan stopped')
        self.send()

    def poll(self):
        if self.fd is not None:
            try:
                for _ in range(8):
                    try:
                        data = os.read(self.fd, 8192)
                    except BlockingIOError:
                        break
                    if not data:
                        break
                    self.pending += data
                    while b'\n' in self.pending:
                        line, self.pending = self.pending.split(b'\n', 1)
                        m = PATTERN.search(line)
                        if m:
                            target, pct, rpm, duty, adc, band = map(int, m.groups())
                            self.last_data = time.monotonic()
                            self.rpm_text.set('Measured: %d RPM' % rpm)
                            self.sensor_text.set('Ball ADC: %d     Band: %s' % (adc, {0: 'between targets', 1: 'TOP', 2: 'MIDDLE', 3: 'BOTTOM'}.get(band, '?')))
                            self.writer.writerow([round(self.last_data-self.started, 3), self.request, target, rpm, duty, adc, band])
                self.log.flush()
                now = time.monotonic()
                if self.request and now - self.last_data > 1.5:
                    self.stop()
                    self.status.set('Telemetry lost — stop requested')
                elif self.request and now - self.last_send >= 0.2:
                    self.send()
            except OSError as error:
                self.disconnect()
                self.status.set('USB connection lost: ' + str(error))
        self.root.after(20, self.poll)

    def close(self):
        self.disconnect()
        self.log.close()
        self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    FanPanel(root)
    root.mainloop()
