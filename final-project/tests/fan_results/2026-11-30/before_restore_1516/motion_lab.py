"""Measure fan/ball dynamics and test hover targets using motion_bench.bin."""
import argparse
from collections import deque
import csv
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import termios
import time
from tune_ball_hover import ball_distance, read_calibration

ROOT = Path(__file__).resolve().parents[1]


def slope(points):
    if len(points)<2:
        return 0.0
    origin=points[-1][0]
    x=[p[0]-origin for p in points]
    y=[p[1] for p in points]
    xm=sum(x)/len(x); ym=sum(y)/len(y)
    denominator=sum((a-xm)**2 for a in x)
    return sum((a-xm)*(b-ym) for a,b in zip(x,y))/denominator if denominator>0 else 0.0


class Motion:
    def __init__(self):
        self.positions=deque();self.velocities=deque()
        self.velocity=self.acceleration=0.0
        self.last_time=None

    def update(self,t,distance):
        dt=.02 if self.last_time is None else t-self.last_time
        self.last_time=t
        # Upward motion reduces distance from the sensor above the ball.
        self.positions.append((t,-distance))
        while len(self.positions)>2 and t-self.positions[0][0]>.12+1e-9:
            self.positions.popleft()
        self.velocity+=dt/(.06+dt)*(slope(self.positions)-self.velocity)
        self.velocities.append((t,self.velocity))
        while len(self.velocities)>2 and t-self.velocities[0][0]>.20+1e-9:
            self.velocities.popleft()
        self.acceleration=slope(self.velocities)


class FanSteps:
    def __init__(self):
        self.phase='rest';self.done=False
        self.schedule=[(2,0),(7,3200),(12,4000),(17,4400),(22,4000)]
    def update(self,s):
        for end,command in self.schedule:
            if s['time_s']<end:
                self.phase='rpm_'+str(command)
                return command
        self.done=True
        return 0


class SensorScan:
    """Record manually positioned ball readings with the fan always stopped."""
    def __init__(self,seconds):
        self.phase='unmarked';self.done=False;self.run_limit=seconds
        self.marker=ROOT/'build/ball_scan_marker.txt'
        self.settings={'fan_rpm':0,'distance_mapping':'unverified; use raw ADC for this scan'}
        self.last_marker_check=-1

    def update(self,s):
        if s['time_s']-self.last_marker_check>=.1:
            self.last_marker_check=s['time_s']
            if self.marker.exists():self.phase=self.marker.read_text().strip() or 'unmarked'
        return 0


class ZoneScan(SensorScan):
    """Observe a manual upward sweep; every fan command remains zero."""
    def __init__(self, seconds):
        from ball_zone import BallZone
        super().__init__(seconds)
        self.zone_tracker = BallZone()
        self.events = self.zone_tracker.events
        self.extra_fields = ['sensor_zone']
        self.diagnostics = {}
        self.settings['zone_detection'] = 'experimental upward sweep; no position correction'

    def update(self, s):
        super().update(s)
        zone = self.zone_tracker.update(s['time_s'], s['adc'])
        self.events = self.zone_tracker.events
        self.diagnostics = {'sensor_zone': zone}
        self.phase = zone
        return 0


class Identify:
    def __init__(self):
        self.phase='rest';self.done=False;self.started=0
        self.command=0;self.hover=4158
        self.history=deque();self.stable=0
        self.punch=4800;self.probes=[];self.direction=1
        self.events=[];self.achieved_since=None

    def change(self,phase,s,command):
        self.phase=phase;self.started=s['time_s'];self.command=round(command)
        self.history.clear();self.achieved_since=None
        self.events.append({'phase':phase,'time_s':s['time_s'],'command_rpm':self.command,
                            'adc':s['adc'],'distance_mm':s['distance_mm'],'velocity_mm_s':s['velocity_mm_s']})
        print('PHASE',phase,'command',self.command,'ADC',s['adc'],flush=True)

    def steady(self,s):
        t=s['time_s'];self.history.append(s.copy())
        while self.history and t-self.history[0]['time_s']>1.2:
            self.history.popleft()
        if len(self.history)<2 or t-self.history[0]['time_s']<1:
            return False
        distances=[x['distance_mm'] for x in self.history]
        speeds=[x['rpm'] for x in self.history]
        mean=sum(distances)/len(distances)
        variation=math.sqrt(sum((x-mean)**2 for x in distances)/len(distances))
        return (variation<12 and max(distances)-min(distances)<70 and max(speeds)-min(speeds)<100
                and abs(slope([(x['time_s'],x['distance_mm']) for x in self.history]))<20)

    def update(self,s):
        t=s['time_s'];elapsed=t-self.started
        if self.phase=='rest':
            if t>=2 and s['rpm']==0:self.change('spin',s,4000)
        elif self.phase=='spin':
            if elapsed>3 and abs(s['rpm']-4000)<100:
                self.change('lift',s,self.punch)
        elif self.phase=='lift':
            if s['adc']>=1650:
                self.change('decelerate',s,self.hover-250)
            elif abs(s['rpm']-self.command)<150:
                self.achieved_since=t if self.achieved_since is None else self.achieved_since
                if t-self.achieved_since>=.8:
                    self.punch=min(6400,self.punch+100)
                    self.change('lift',s,self.punch)
        elif self.phase=='decelerate':
            if s['rpm']<=self.hover+80:self.change('hover',s,self.hover)
        elif self.phase=='hover':
            if self.steady(s) and 1700<=s['adc']<=3000:
                # Preserve the command; measured RPM is a separate observation.
                self.origin=sum(x['distance_mm'] for x in self.history)/len(self.history)
                self.origin_velocity=s['velocity_mm_s']
                self.probe_start=t
                self.change('probe',s,self.hover+self.direction*200)
            elif elapsed>10:
                self.done=True
                self.events.append({'stop':'hover not established'})
        elif self.phase=='probe':
            movement=self.direction*(self.origin-s['distance_mm'])
            excursion=abs(s['distance_mm']-self.origin)
            if (excursion>=30 and elapsed>=.15) or (excursion>=15 and abs(s['velocity_mm_s'])>=150):
                self.probes.append({'direction':self.direction,'start_s':self.probe_start,
                                    'end_s':t,'start_distance_mm':self.origin,
                                    'end_distance_mm':s['distance_mm'],'command_rpm':self.command,
                                    'measured_rpm':s['rpm'],'velocity_mm_s':s['velocity_mm_s'],
                                    'acceleration_mm_s2':s['acceleration_mm_s2']})
                self.change('recover',s,self.hover)
            elif elapsed>=1 and abs(s['rpm']-self.command)<150:
                next_command=max(3000,min(6400,self.command+self.direction*100))
                if next_command==self.command:self.done=True
                else:self.change('probe',s,next_command)
        elif self.phase=='recover':
            if elapsed>1 and self.steady(s):
                if len(self.probes)>=4:self.done=True
                else:
                    self.direction=-self.direction
                    self.change('hover',s,self.hover)
            elif elapsed>6:
                self.done=True
                self.events.append({'stop':'did not recover stable hover'})
        return 0 if self.done else self.command


class VelocityControl:
    """Height -> desired velocity -> airflow correction. Gains come from a model."""
    def __init__(self,model,target_distance):
        self.model=model;self.target=target_distance
        self.integral=0.0;self.desired_velocity=0.0
        self.p=0.0
    def update(self,distance,velocity,dt):
        m=self.model
        error=distance-self.target
        # Predict position at the measured actuator delay before choosing speed.
        error-=velocity*m['delay_s']
        self.desired_velocity=max(-m['max_velocity_mm_s'],min(m['max_velocity_mm_s'],m['position_gain']*error))
        speed_error=self.desired_velocity-velocity
        # Limit the upward correction near the upper target, including a brief
        # downward reading. Negative corrections still act on the full rise rate.
        upward_limit=m.get('upward_speed_error_limit_mm_s')
        if upward_limit is not None:
            speed_error=min(speed_error,upward_limit)
        self.p=m['velocity_kp']*speed_error
        candidate=self.integral+m['velocity_ki']*speed_error*dt
        output=m['hover_command_rpm']+m['velocity_kp']*speed_error+candidate
        if not ((output>6400 and speed_error>0) or (output<0 and speed_error<0)):
            self.integral=max(-m['hover_command_rpm'],min(6400-m['hover_command_rpm'],candidate))
        return round(max(0,min(6400,m['hover_command_rpm']+m['velocity_kp']*speed_error+self.integral)))



class HoverSequence(Identify):
    """Use motion feedback for bottom, middle, top; verify each continuous hold."""
    def __init__(self):
        super().__init__()
        self.targets=[('bottom',565),('middle',403),('top',239)]
        self.run_limit=110
        self.index=0;self.controller=None;self.previous_time=None
        self.hold_since=None;self.results=[];self.hold_time=0.0
        self.last_control=None;self.control_history=deque()
        self.required_hold=5
        self.reset_integral_on_target_change=False
        from height_pid import DerivativeFilter
        self.fast_motion=DerivativeFilter(.03,1)
        self.fast_time=None
        # Conservative initial outer-loop gains; inner RPM tuning is unchanged.
        self.settings=dict(delay_s=.15,max_velocity_mm_s=60,position_gain=1.0,
                           hover_command_rpm=4050,velocity_kp=1.5,velocity_ki=1.0)

    def begin_target(self,s):
        name,distance=self.targets[self.index]
        self.settings['upward_speed_error_limit_mm_s']=40 if name=='top' else None
        if self.controller is None:
            self.controller=VelocityControl(self.settings,distance)
        else:
            self.controller.target=distance
            if self.reset_integral_on_target_change:
                self.controller.integral=0.0
        self.change(name,s,self.command)
        self.hold_since=None;self.hold_time=0.0
        self.previous_time=s['time_s']
        print('TARGET',name,'distance',distance,'mm; continuous hold',self.required_hold,'s',flush=True)

    def update(self,s):
        if s['adc']>=3100:
            self.done=True
            self.failure='upper sensor limit reached'
            return 0
        motion_dt=.02 if self.fast_time is None else s['time_s']-self.fast_time
        self.fast_time=s['time_s']
        self.fast_motion.update(-s['distance_mm'],motion_dt)
        velocity=self.fast_motion.velocity
        if self.controller is None:
            # Catch the first rise at bottom; do not establish a middle hover first.
            if self.phase=='lift' and s['adc']>=1600 and velocity>=80:
                self.command=self.settings['hover_command_rpm']
                self.begin_target(s)
                self.command=self.controller.update(s['distance_mm'],velocity,.02)
                self.last_control=s['time_s']
                return self.command
            if self.phase=='hover':
                if self.steady(s):self.begin_target(s)
                elif s['time_s']-self.started>10:
                    self.done=True;self.events.append({'stop':'initial hover not established'})
                return 0 if self.done else self.command
            return super().update(s)
        t=s['time_s'];dt=t-self.previous_time;self.previous_time=t
        name,target=self.targets[self.index]
        self.control_history.append((t,-s['distance_mm']))
        while len(self.control_history)>2 and t-self.control_history[0][0]>.12:
            self.control_history.popleft()
        if self.last_control is None:self.last_control=t
        if t-self.last_control>=.02-0.000001:
            interval=t-self.last_control
            self.command=self.controller.update(s['distance_mm'],velocity,interval)
            self.last_control=t
        lower,upper={'top':(2500,3200),'bottom':(1700,2100),'middle':(2250,2450)}[name]
        inside=lower<=s['adc']<=upper
        if inside:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
        else:
            self.hold_since=None;self.hold_time=0.0
        self.diagnostics=dict(phase=name,target_distance_mm=target,
                              estimated_distance_mm=s['distance_mm'],
                              control_velocity_mm_s=s['velocity_mm_s'],
                              p_rpm=self.controller.p,
                              i_rpm=self.controller.integral,d_rpm=0,hold_s=self.hold_time)
        if self.hold_time>=self.required_hold:
            self.results.append(dict(target=name,hold_seconds=self.hold_time,end_s=t,
                                     adc=s['adc'],distance_mm=s['distance_mm']))
            print('HOLD COMPLETE',self.results[-1],flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.begin_target(s)
        return self.command



class AscendingSequence(Identify):
    """Saved motion controller, current telemetry, ascending targets only."""
    def __init__(self):
        super().__init__()
        from ball_motion import BallMotion
        self.motion=BallMotion()
        self.targets=[('bottom',565),('middle',403),('top',239)]
        self.index=0;self.controller=None;self.results=[]
        self.hold_since=None;self.hold_time=0.0
        self.last_control=None;self.run_limit=110
        self.settings=dict(controller='saved MotionController',initial_hover_rpm=4250,
                           launch_rpm=5150,minimum_launch_adc=1450)
        self.hold_commands=[]

    def start_target(self,s,hover):
        from ball_motion import MotionController
        name,distance=self.targets[self.index]
        self.controller=MotionController(hover)
        self.change(name,s,self.command)
        self.last_control=s['time_s']
        self.hold_since=None;self.hold_time=0.0;self.hold_commands=[]
        print('TARGET',name,'5 continuous seconds in calibrated band',flush=True)

    def update(self,s):
        t=s['time_s']
        if self.controller is None:
            if self.phase=='rest' and t>=2 and s['rpm']==0:
                self.change('spin',s,4000)
            elif self.phase=='spin' and t-self.started>=3 and abs(s['rpm']-4000)<100:
                self.start_target(s,4250)
            return self.command
        self.motion.update(t,s['distance_mm'])
        name,target=self.targets[self.index]
        if t-self.last_control>=.1:
            dt=t-self.last_control
            # Lower-zone flutter must not end the first lift before actual progress.
            if self.controller.boosting and s['adc']<1450:
                self.command=self.controller.launch_rpm
            else:
                self.command=self.controller.update(self.motion,target,dt)
            self.last_control=t
        lo,hi={'bottom':(1700,2100),'middle':(2250,2450),'top':(2500,3200)}[name]
        if lo<=s['adc']<=hi:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
            self.hold_commands.append(self.command)
        else:
            self.hold_since=None;self.hold_time=0.0;self.hold_commands=[]
        if self.hold_time>=5:
            hover=round(sum(self.hold_commands)/len(self.hold_commands))
            result=dict(target=name,hold_seconds=self.hold_time,end_s=t,adc=s['adc'],hover_command_rpm=hover)
            self.results.append(result);print('HOLD COMPLETE',result,flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.start_target(s,hover)
        return self.command


class BottomCapture(Identify):
    """Isolate the first lift with the measured deceleration and hover commands."""
    def __init__(self):
        super().__init__()
        self.run_limit=35;self.results=[];self.hold_time=0;self.hold_since=None
        self.settings=dict(lift_cut_adc=1500,deceleration_rpm=3908,hover_rpm=4158)
    def update(self,s):
        t=s['time_s']
        if self.phase=='lift' and s['adc']>=self.settings['lift_cut_adc']:
            self.change('decelerate',s,3908)
            return self.command
        if self.phase=='hover':
            if 1700<=s['adc']<=2100:
                if self.hold_since is None:self.hold_since=t
                self.hold_time=t-self.hold_since
            else:self.hold_since=None;self.hold_time=0
            if self.hold_time>=5:
                self.results.append(dict(target='bottom',hold_seconds=self.hold_time,adc=s['adc'],end_s=t))
                print('HOLD COMPLETE',self.results[-1],flush=True)
                self.done=True;return 0
            if t-self.started>9:
                self.events.append(dict(stop='bottom capture not achieved',adc=s['adc']))
                self.done=True;return 0
            return self.command
        return super().update(s)


class FeedbackSequence:
    """One continuous controller for lift, motion, and holding; no launch state."""
    def __init__(self):
        from feedback_hover import HeightFeedback,MotionEstimate
        self.settings=dict(hover_rpm=4158,position_gain=1.0,velocity_gain=2.0,
                           integral_gain=1.0,maximum_speed=150,requested_acceleration=100)
        self.controller=HeightFeedback(**self.settings)
        self.motion=MotionEstimate()
        self.targets=[('bottom',565,1700,2100),('middle',403,2250,2450),('top',239,2500,3200)]
        self.index=0;self.phase='rest';self.done=False;self.run_limit=110
        self.command=0;self.last_time=None;self.last_control=None
        self.hold_since=None;self.hold_time=0.;self.results=[];self.events=[]

    def update(self,s):
        t=s['time_s']
        if self.phase=='rest':
            if t<2 or s['rpm']!=0:return 0
            self.phase=self.targets[0][0]
            self.last_time=t-.02;self.last_control=t-.05
            print('FEEDBACK CONTROL: bottom -> middle -> top',flush=True)
        dt=t-self.last_time;self.last_time=t
        if dt<=0:return self.command
        self.motion.update(-s['distance_mm'],dt)
        name,distance,lo,hi=self.targets[self.index]
        if t-self.last_control>=.05:
            self.command=self.controller.update(-distance,self.motion.position,
                                                self.motion.velocity,s['rpm'],t-self.last_control)
            self.last_control=t
        if lo<=s['adc']<=hi:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
        else:self.hold_since=None;self.hold_time=0
        if self.hold_time>=5:
            result=dict(target=name,hold_seconds=self.hold_time,adc=s['adc'],end_s=t,
                        command_rpm=self.command,learned_bias_rpm=self.controller.bias)
            self.results.append(result);print('HOLD COMPLETE',result,flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.phase=self.targets[self.index][0]
            self.controller.target_transition=True
            self.hold_since=None;self.hold_time=0
            print('TARGET',self.phase,flush=True)
        return self.command


def verify_fan_stopped(fd):
    """Keep the serial port until fresh telemetry confirms zero speed and drive."""
    termios.tcflush(fd,termios.TCIFLUSH)
    os.write(fd,b'x')
    termios.tcdrain(fd)
    pending=b'';start=time.monotonic();zero_since=None;last=None;last_stop=start
    while time.monotonic()-start<15:
        if time.monotonic()-last_stop>=0.2:
            os.write(fd,b'x');last_stop=time.monotonic()
        if not select.select([fd],[],[],.1)[0]:continue
        pending+=os.read(fd,8192)
        while b'\n' in pending:
            line,pending=pending.split(b'\n',1);parts=line.split()
            if len(parts)!=9 or parts[0]!=b'M':continue
            try:values=list(map(int,parts[1:]))
            except ValueError:continue
            last=dict(rpm=values[3],target_rpm=values[4],duty=values[5])
            now=time.monotonic()
            if now-start>=1 and values[3:6]==[0,0,0] and values[7]==0:
                if zero_since is None:zero_since=now
                if now-zero_since>=.5:return dict(confirmed=True,**last)
            else:zero_since=None
    return dict(confirmed=False,last_telemetry=last)


def stop_only():
    fd=os.open('/dev/ttyACM0',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        a=termios.tcgetattr(fd);a[0]=a[1]=a[3]=0;a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        a[4]=a[5]=termios.B115200;a[6][termios.VMIN]=a[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,a)
        print('FAN STOP CHECK:',verify_fan_stopped(fd),flush=True)
    finally:
        os.close(fd)


def run(plan,label):
    path=ROOT/'build/fan_logs'/('motion_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    path.parent.mkdir(exist_ok=True,parents=True)
    fd=os.open('/dev/ttyACM0',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    start=last_data=last_send=time.monotonic();pending=b'';stamp=None;t=0.0
    request=0;last_print=0;outcome='interrupted';motion=Motion();calibration=read_calibration()
    fields=['time_s','mcu_us','raw','adc','distance_mm','velocity_mm_s','acceleration_mm_s2','rpm','target','duty','band','stop','request','desired_rpm','phase','target_distance_mm','reference_distance_mm','estimated_distance_mm','control_velocity_mm_s','p_rpm','i_rpm','d_rpm','hold_s']
    fields += getattr(plan, 'extra_fields', [])
    def send(value):os.write(fd,('r%d\n'%value).encode())
    try:
        fcntl.ioctl(fd,termios.TIOCEXCL)
        a=termios.tcgetattr(fd);a[0]=a[1]=a[3]=0;a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        a[4]=a[5]=termios.B115200;a[6][termios.VMIN]=a[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,a);termios.tcflush(fd,termios.TCIFLUSH);os.write(fd,b'x')
        stopped=verify_fan_stopped(fd)
        if not stopped['confirmed']:raise RuntimeError('Cannot establish a stopped, cleared starting state')
        termios.tcflush(fd,termios.TCIFLUSH)
        start=last_data=last_send=time.monotonic()
        print('LOG',path.with_suffix('.csv'),flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
            while True:
                now=time.monotonic()
                if now-start>getattr(plan,'run_limit',55):outcome='host time limit';break
                if now-last_data>.5:outcome='telemetry timeout';break
                if now-last_send>.1:send(request);last_send=now
                if not select.select([fd],[],[],.01)[0]:continue
                pending+=os.read(fd,8192)
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1);parts=line.split()
                    if len(parts)!=9 or parts[0]!=b'M':continue
                    values=list(map(int,parts[1:]));last_data=now
                    dt=0 if stamp is None else ((values[0]-stamp)&0xFFFFFFFF)/1e6;stamp=values[0]
                    if dt>.2:
                        if request==0 and t<2:
                            # Discard an old USB packet before fresh stopped samples.
                            t=0;motion=Motion();continue
                        outcome='sample timing gap';return
                    if dt<=0:continue
                    t+=dt
                    s=dict(zip(['mcu_us','raw','adc','rpm','target','duty','band','stop'],values))
                    s['time_s']=t;s['distance_mm']=ball_distance(s['adc'],calibration)
                    motion.update(t,s['distance_mm']);s['velocity_mm_s']=motion.velocity;s['acceleration_mm_s2']=motion.acceleration
                    if s['stop']:
                        outcome='firmware stop '+str(s['stop']);next_request=0
                    else:next_request=plan.update(s)
                    s['desired_rpm']=next_request
                    feedback_gain=getattr(plan,'fan_feedback_gain',0)
                    if next_request>0 and s['rpm']>0 and feedback_gain>0:
                        next_request=round(max(0,min(6400,next_request+feedback_gain*(next_request-s['rpm']))))
                    if next_request!=request:
                        request=next_request;send(request);last_send=now
                    s['request']=request;s['phase']=plan.phase;s.update(getattr(plan,'diagnostics',{}));writer.writerow(s);f.flush()
                    if now-last_print>=.5:
                        if isinstance(plan, ZoneScan):
                            print('%s | ADC %d | Fan RPM %d | command %d'%(plan.phase,s['adc'],s['rpm'],request),flush=True)
                        else:
                            print('%s | ADC %d | RPM %d -> %d | v %.0f mm/s | Hold %.1f / %.1f s'%(plan.phase,s['adc'],s['rpm'],request,motion.velocity,getattr(plan,'hold_time',0),getattr(plan,'required_hold',5)),flush=True)
                            if plan.phase in getattr(plan,'center_targets',[]) and 'center_error_adc' in s:
                                print('Center ADC %.0f / %.0f | error %+.0f'%(s['mean_adc'],s['target_adc'],s['center_error_adc']),flush=True)
                        last_print=now
                    if s['stop']:return
                    if plan.done:outcome=getattr(plan,'failure',None) or 'complete';return
    except KeyboardInterrupt:
        outcome='interrupted; stop sent'
    except OSError as error:
        outcome='serial error: '+str(error)
    finally:
        previous_interrupt=signal.signal(signal.SIGINT,signal.SIG_IGN)
        stopped=dict(confirmed=False)
        try:
            stopped=verify_fan_stopped(fd)
        except OSError as error:
            stopped=dict(confirmed=False,error=str(error))
        finally:
            try:fcntl.ioctl(fd,termios.TIOCNXCL)
            except OSError as error:stopped['release_error']=str(error)
            os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome':outcome,'events':getattr(plan,'events',[]),'probes':getattr(plan,'probes',[]),'results':getattr(plan,'results',[]),'settings':getattr(plan,'settings',{}),'stop_verification':stopped},indent=2)+'\n')
        print('STOPPED:',outcome,flush=True)
        print('FAN STOP CHECK:',stopped,flush=True)
        signal.signal(signal.SIGINT,previous_interrupt)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['fan','identify','sequence','ascending','bottom-capture','feedback'])
    args=parser.parse_args()
    run({'fan':FanSteps,'identify':Identify,'sequence':HoverSequence,'ascending':AscendingSequence,'bottom-capture':BottomCapture,'feedback':FeedbackSequence}[args.mode](),args.mode)
