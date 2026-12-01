"""Motion-feedback bench sequence: bottom, middle, top; hold each for 5 s."""
import csv
from collections import deque
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import termios
import time
from measure_ball_burst import PATTERN
from tune_ball_hover import read_calibration, ball_distance
from ball_motion import BallMotion, AcquireHoverController, HoverMoveController

ROOT = Path(__file__).resolve().parents[1]
BASELINE_RPM = 4000
HOLD_SECONDS = 5.0
CUTOFF_ADC = 3200
TARGET_TIMEOUT_SECONDS = 30
RUN_TIMEOUT_SECONDS = 75
AIRBORNE_PUNCH_RPM = 4750
PUNCH_INCREASE_RPM = 600
HOVER_MOTION_WINDOW_S = 1.0
HOVER_MAX_SPEED_MM_S = 30
# name, calibration index, band number, initial hover estimate
TARGETS = [('prepare_middle', 1, 2, 4158), ('bottom', 0, 3, 4135), ('middle', 1, 2, 4158), ('top', 2, 1, 4325)]


class Sequence:
    def __init__(self):
        self.calibration = read_calibration()
        self.motion = BallMotion()
        self.index = 0
        self.phase = 'idle'
        self.hold_time = 0.0
        self.previous_inside = False
        self.request = 0
        self.results = []
        self.pid = None
        self.last_time = 0.0
        self.hover_samples = deque()
        self.hover_command_rpm = None
        self.hover_rpm_sum = 0.0
        self.hover_seconds = 0.0
        self.hover_estimates = json.loads((ROOT/'tests/fan_results/2026-11-30/hover_learning.json').read_text())
        self.motion_history = []

    def start_target(self, index, now):
        self.index = index
        hover = TARGETS[index][3] if self.hover_command_rpm is None else self.hover_command_rpm
        self.pid = AcquireHoverController(hover) if index == 0 else HoverMoveController(hover)
        name = TARGETS[index][0]
        if index>0 and name in self.hover_estimates:
            self.pid.arrival_hover = self.hover_estimates[name]['command_rpm']
            self.pid.correction_limit = 120
        self.target_started = self.last_control = self.last_time = now
        self.phase = 'control'
        self.hold_time = 0.0
        self.previous_inside = False
        self.hover_samples.clear()
        self.hover_rpm_sum = self.hover_seconds = 0.0
        self.request = BASELINE_RPM if index == 0 else round(hover)
        return self.request

    def tick(self, now, adc, band, measured_rpm=4250, command_rpm=None):
        if command_rpm is None:
            command_rpm = self.request
        if adc > CUTOFF_ADC or adc < 500:
            self.phase = 'position stop'
            self.request = 0
            return 0
        dt = now-self.last_time
        self.last_time = now
        if dt < 0 or dt > 0.5:
            self.phase = 'timing stop'
            self.request = 0
            return 0
        if dt == 0:
            return self.request
        name, point, expected_band, hover = TARGETS[self.index]
        distance = ball_distance(adc, self.calibration)
        self.motion.update(now, distance)
        # Preparation learns an airborne equilibrium; it is not a scored target.
        # The three requested holds still use their original calibrated bands.
        inside = 2000 <= adc <= 2700 if name == 'prepare_middle' else band == expected_band
        if inside and not self.previous_inside:
            # Do not carry a descent correction through the target while falling,
            # or a climb correction through it while rising.
            if self.pid.integral*self.motion.velocity > 0:
                self.pid.integral = 0.0
        if now-self.target_started > TARGET_TIMEOUT_SECONDS:
            self.phase = 'target timeout'
            self.request = 0
            return 0
        if self.phase != 'control':
            return self.request
        if now-self.last_control >= 0.1:
            if isinstance(self.pid, HoverMoveController):
                event_count = len(self.pid.events)
                self.request = self.pid.update(self.motion, self.calibration[point][1], now-self.last_control, inside, measured_rpm)
                for event in self.pid.events[event_count:]:
                    self.motion_history.append({'target':name,'elapsed_s':now,**event})
                    print('MOTION: '+json.dumps(event),flush=True)
                if self.pid.mode == 'no response':
                    self.phase = 'no movement stop'
            else:
                self.request = self.pid.update(self.motion, self.calibration[point][1], now-self.last_control, measured_rpm)
            self.last_control = now
        if inside and self.previous_inside:
            self.hold_time += dt
            self.hover_rpm_sum += measured_rpm*dt
            self.hover_seconds += dt
        else:
            self.hold_time = 0.0
            self.hover_rpm_sum = self.hover_seconds = 0.0
            self.hover_samples.clear()
        if inside:
            self.hover_samples.append((now, distance, measured_rpm, command_rpm))
            while len(self.hover_samples)>2 and now-self.hover_samples[1][0]>=HOVER_MOTION_WINDOW_S:
                self.hover_samples.popleft()
        self.previous_inside = inside
        hover_speed = float('inf')
        if len(self.hover_samples)>1:
            first_time, first_distance, first_rpm, first_command = self.hover_samples[0]
            if now-first_time >= 0.8*HOVER_MOTION_WINDOW_S:
                hover_speed = (first_distance-distance)/(now-first_time)
        required_hold = 2 if name == 'prepare_middle' else HOLD_SECONDS
        quiet = (self.hover_samples and
                 max(x[1] for x in self.hover_samples)-min(x[1] for x in self.hover_samples)<=50 and
                 max(x[2] for x in self.hover_samples)-min(x[2] for x in self.hover_samples)<=180)
        if name == 'prepare_middle' and self.hover_samples:
            quiet = quiet and max(x[3] for x in self.hover_samples)==min(x[3] for x in self.hover_samples)
        if self.hold_time >= required_hold and abs(hover_speed)<=HOVER_MAX_SPEED_MM_S and measured_rpm>0 and quiet:
            samples = list(self.hover_samples)
            duration = samples[-1][0]-samples[0][0]
            self.hover_command_rpm = round(sum((b[0]-a[0])*(a[3]+b[3])/2 for a,b in zip(samples,samples[1:]))/duration)
            measured_hover = round(sum((b[0]-a[0])*(a[2]+b[2])/2 for a,b in zip(samples,samples[1:]))/duration)
            self.results.append({'target': name, 'continuous_hold_s': round(self.hold_time, 3),
                                 'end_time_s': now, 'measured_hover_rpm':measured_hover,
                                 'hover_command_rpm':self.hover_command_rpm,
                                 'average_upward_speed_mm_s':hover_speed})
            if self.index == len(TARGETS)-1:
                self.phase = 'done'
                self.request = 0
            else:
                self.start_target(self.index+1, now)
        return self.request


def run(sequence=None, log_name='bottom_top'):
    path = ROOT/'build/fan_logs'/(log_name+'_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    path.parent.mkdir(parents=True, exist_ok=True)
    seq = Sequence() if sequence is None else sequence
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
            writer.writerow(['elapsed_s','target','phase','request_rpm','board_target_rpm','measured_rpm','duty','ball_adc','band','continuous_hold_s','distance_mm','upward_velocity_mm_s','upward_acceleration_mm_s2'])
            while True:
                now=time.monotonic()
                if now-last_data>0.8:
                    outcome='telemetry timeout';break
                if phase in ['rest','baseline'] and now-phase_started>20:
                    outcome=phase+' timeout';break
                if now-began>RUN_TIMEOUT_SECONDS:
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
                                print('Establishing middle hover before the bottom-middle-top sequence.',flush=True)
                        else:stable_since=None
                    elif phase=='sequence':
                        previous_index,previous_phase=seq.index,seq.phase
                        previous_request=requested
                        requested=seq.tick(elapsed,adc,band,rpm,target)
                        if seq.index!=previous_index:
                            print(TARGETS[previous_index][0].upper()+' HOVER VERIFIED at '+str(seq.hover_command_rpm)+' RPM. Moving to '+TARGETS[seq.index][0]+'.',flush=True)
                        if seq.phase!=previous_phase or requested!=previous_request:
                            send(requested);last_send=now
                        if seq.phase != 'control':
                            outcome=seq.phase
                            writer.writerow([elapsed,TARGETS[seq.index][0],seq.phase,requested,target,rpm,duty,adc,band,seq.hold_time,seq.motion.distance,seq.motion.velocity,seq.motion.acceleration])
                            return
                    writer.writerow([round(elapsed,4),TARGETS[seq.index][0],seq.phase if phase=='sequence' else phase,requested,target,rpm,duty,adc,band,round(seq.hold_time,3),seq.motion.distance,seq.motion.velocity,seq.motion.acceleration])
                    if now-last_print>=0.5:
                        print('%s %s | ADC %d | RPM %d -> %d | Hold %.1f / 5 s'%(TARGETS[seq.index][0],seq.phase if phase=='sequence' else phase,adc,rpm,requested,seq.hold_time),flush=True)
                        last_print=now
                f.flush()
    except KeyboardInterrupt:
        outcome='interrupted; stop command sent'
    except OSError as error:
        outcome='serial error: '+str(error)
    finally:
        try:send(0)
        except OSError:print('Stop not delivered; command timeout should stop fan.',flush=True)
        try:fcntl.ioctl(fd,termios.TIOCNXCL)
        except OSError:pass
        os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome':outcome,'results':seq.results,'targets':TARGETS,'maximum_rpm':6400,'cutoff_adc':CUTOFF_ADC,
                                                       'motion_history':seq.motion_history,
                                                       'target_timeout_s':TARGET_TIMEOUT_SECONDS,'run_timeout_s':RUN_TIMEOUT_SECONDS,
                                                       'airborne_punch_rpm':AIRBORNE_PUNCH_RPM},indent=2)+'\n')
        print('Stopped: '+outcome+'. Serial port released.',flush=True)


if __name__=='__main__':
    run()
