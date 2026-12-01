"""Bench sequence: burst-assisted lift, bottom hold 5 s, then top hold 5 s."""
import csv
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import termios
import time
from measure_ball_burst import PATTERN
from tune_ball_hover import HeightPID, read_calibration, ball_distance

ROOT = Path(__file__).resolve().parents[1]
BASELINE_RPM = 4000
BURST_RPM = 5150
HOLD_SECONDS = 5.0
CUTOFF_ADC = 3200
# name, calibration index, band number, initial hover estimate, burst duration
TARGETS = [('bottom', 0, 3, 4250, 1.85), ('top', 2, 1, 4000, 0.60)]


class Sequence:
    def __init__(self):
        self.calibration = read_calibration()
        self.index = 0
        self.phase = 'idle'
        self.hold_time = 0.0
        self.previous_inside = False
        self.request = 0
        self.results = []
        self.pid = None
        self.attempts = 0
        self.last_time = 0.0

    def start_target(self, index, now):
        self.index = index
        name, point, band, hover, duration = TARGETS[index]
        self.pid = HeightPID(hover=hover, kp=1.0 if index == 0 else 0.6,
                             ki=0.05, kd=0.5, minimum=3700, maximum=4800)
        self.target_started = self.phase_started = self.last_control = self.last_time = now
        self.phase = 'burst'
        self.burst_duration = duration
        self.hold_time = 0.0
        self.previous_inside = False
        self.attempts = 1
        self.request = BURST_RPM
        return self.request

    def tick(self, now, adc, band):
        if adc > CUTOFF_ADC or adc < 500:
            self.phase = 'position stop'
            self.request = 0
            return 0
        dt = now - self.last_time
        self.last_time = now
        if dt < 0 or dt > 0.5:
            self.phase = 'timing stop'
            self.request = 0
            return 0
        name, point, expected_band, hover, initial_duration = TARGETS[self.index]
        distance = ball_distance(adc, self.calibration)
        target_distance = self.calibration[point][1]
        if now - self.target_started > 120:
            self.phase = 'target timeout'
            self.request = 0
            return 0
        if self.phase == 'burst':
            # End the top transfer pulse early if it already reaches the top band.
            if now-self.phase_started >= self.burst_duration or band == expected_band:
                self.phase = 'control'
                self.phase_started = now
                self.pid.previous_distance = distance
                self.last_control = now
                self.request = self.pid.update(distance, target_distance, 0.1)
            return self.request
        if self.phase != 'control':
            return self.request
        if now-self.last_control >= 0.1:
            self.request = self.pid.update(distance, target_distance, now-self.last_control)
            self.last_control = now
        inside = band == expected_band
        if inside and self.previous_inside:
            self.hold_time += dt
        else:
            self.hold_time = 0.0
        self.previous_inside = inside
        if self.hold_time >= HOLD_SECONDS:
            self.results.append({'target': name, 'continuous_hold_s': round(self.hold_time, 3)})
            if self.index == len(TARGETS)-1:
                self.phase = 'done'
                self.request = 0
            else:
                self.start_target(self.index+1, now)
            return self.request
        # Retry only after the response to the previous pulse has had time to develop.
        below = adc < (1600 if self.index == 0 else 2400)
        if below and now-self.phase_started > 6 and self.pid.velocity >= -10:
            if self.attempts >= 3:
                self.phase = 'recovery limit'
                self.request = 0
                return 0
            self.attempts += 1
            self.phase = 'burst'
            self.phase_started = now
            self.burst_duration = initial_duration if adc < 1500 else min(1.0, initial_duration+0.15)
            self.hold_time = 0
            self.previous_inside = False
            self.request = BURST_RPM
        return self.request


def run():
    path = ROOT/'build/fan_logs'/('bottom_top_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    path.parent.mkdir(parents=True, exist_ok=True)
    seq = Sequence()
    fd = os.open('/dev/ttyACM0', os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    pending = b''
    outcome = 'interrupted'
    phase = 'rest'
    requested = 0
    began = last_data = last_send = time.monotonic()
    phase_started = began
    stable_since = None
    last_stamp = None
    elapsed = 0.0
    last_print = 0

    def send(rpm):
        os.write(fd, ('r%d\n'%rpm).encode() if rpm else b'x')

    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        a=termios.tcgetattr(fd); a[0]=a[1]=a[3]=0
        a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        a[4]=a[5]=termios.B115200; a[6][termios.VMIN]=a[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,a); termios.tcflush(fd,termios.TCIFLUSH)
        send(0)
        print('Recording: '+str(path.with_suffix('.csv')),flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer=csv.writer(f)
            writer.writerow(['elapsed_s','target','phase','request_rpm','board_target_rpm','measured_rpm','duty','ball_adc','band','continuous_hold_s'])
            while True:
                now=time.monotonic()
                if now-last_data>0.8:
                    outcome='telemetry timeout';break
                if phase in ['rest','baseline'] and now-phase_started>20:
                    outcome=phase+' timeout';break
                if now-began>280:
                    outcome='sequence timeout';break
                if requested and now-last_send>=0.2:
                    send(requested);last_send=now
                if not select.select([fd],[],[],0.02)[0]:continue
                pending+=os.read(fd,8192)
                readings=[]
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1)
                    m=PATTERN.search(line)
                    if m:readings.append(tuple(map(int,m.groups())))
                for target,pct,rpm,duty,adc,band,stamp in readings:
                    last_data=now
                    dt=0 if last_stamp is None else ((stamp-last_stamp)&0xFFFFFFFF)/1e6
                    last_stamp=stamp
                    if dt>0.5:
                        if phase=='rest':dt=0
                        else:outcome='sensor timing gap';return
                    elapsed+=dt
                    if phase!='rest' and adc>CUTOFF_ADC:
                        outcome='ADC cutoff reached';return
                    if phase=='rest' and now-began>=3 and target==0 and rpm==0 and adc<1700:
                        phase='baseline';phase_started=now;requested=BASELINE_RPM
                        send(requested);last_send=now
                        print('Establishing baseline.',flush=True)
                    elif phase=='baseline':
                        if target==BASELINE_RPM and abs(rpm-BASELINE_RPM)<=120:
                            stable_since=now if stable_since is None else stable_since
                            if now-stable_since>=1:
                                phase='sequence';requested=seq.start_target(0,elapsed)
                                send(requested);last_send=now
                                print('Bottom lift burst started.',flush=True)
                        else:stable_since=None
                    elif phase=='sequence':
                        previous_index,previous_phase=seq.index,seq.phase
                        requested=seq.tick(elapsed,adc,band)
                        if seq.index!=previous_index:
                            print('BOTTOM HELD FOR 5 SECONDS. Moving to top.',flush=True)
                        if seq.phase!=previous_phase:
                            send(requested);last_send=now
                        if seq.phase not in ['control','burst']:
                            outcome=seq.phase
                            writer.writerow([elapsed,TARGETS[seq.index][0],seq.phase,requested,target,rpm,duty,adc,band,seq.hold_time])
                            return
                    writer.writerow([round(elapsed,4),TARGETS[seq.index][0],seq.phase if phase=='sequence' else phase,requested,target,rpm,duty,adc,band,round(seq.hold_time,3)])
                    if now-last_print>=0.5:
                        print('%s %s | ADC %d | RPM %d -> %d | Hold %.1f / 5 s'%(TARGETS[seq.index][0],seq.phase if phase=='sequence' else phase,adc,rpm,requested,seq.hold_time),flush=True)
                        last_print=now
                f.flush()
    except KeyboardInterrupt:
        outcome='stopped by user'
    except OSError as error:
        outcome='serial error: '+str(error)
    finally:
        try:send(0)
        except OSError:print('Stop not delivered; command timeout should stop fan.',flush=True)
        try:fcntl.ioctl(fd,termios.TIOCNXCL)
        except OSError:pass
        os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome':outcome,'results':seq.results,'targets':TARGETS,'burst_rpm':BURST_RPM,'cutoff_adc':CUTOFF_ADC},indent=2)+'\n')
        print('Stopped: '+outcome+'. Serial port released.',flush=True)


if __name__=='__main__':
    run()
