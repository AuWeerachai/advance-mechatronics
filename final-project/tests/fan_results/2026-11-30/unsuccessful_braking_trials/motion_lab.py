"""Measure fan/ball dynamics using motion_bench.bin. No fixed-height sequence."""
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
    def update(self,distance,velocity,dt):
        m=self.model
        error=distance-self.target
        # Predict position at the measured actuator delay before choosing speed.
        error-=velocity*m['delay_s']
        self.desired_velocity=max(-m['max_velocity_mm_s'],min(m['max_velocity_mm_s'],m['position_gain']*error))
        speed_error=self.desired_velocity-velocity
        candidate=self.integral+m['velocity_ki']*speed_error*dt
        output=m['hover_command_rpm']+m['velocity_kp']*speed_error+candidate
        if not ((output>6400 and speed_error>0) or (output<0 and speed_error<0)):
            self.integral=max(-m['hover_command_rpm'],min(6400-m['hover_command_rpm'],candidate))
        return round(max(0,min(6400,m['hover_command_rpm']+m['velocity_kp']*speed_error+self.integral)))



class HoverSequence(Identify):
    """Use motion feedback for top, bottom, middle; verify each continuous hold."""
    def __init__(self):
        super().__init__()
        self.targets=[('top',239),('bottom',565),('middle',403)]
        self.run_limit=110
        self.index=0;self.controller=None;self.previous_time=None
        self.hold_since=None;self.results=[];self.hold_time=0.0
        self.last_control=None;self.control_history=deque()
        self.relaunch=False;self.relaunch_started=None
        self.braking_since=None
        self.brake_direction=0
        self.brake_slow_since=None
        # Conservative initial outer-loop gains; inner RPM tuning is unchanged.
        self.settings=dict(delay_s=.6,max_velocity_mm_s=65,position_gain=.8,
                           hover_command_rpm=4158,velocity_kp=.8,velocity_ki=.5)

    def begin_target(self,s):
        name,distance=self.targets[self.index]
        if self.controller is None:
            self.controller=VelocityControl(self.settings,distance)
        else:
            self.controller.target=distance
            self.controller.integral=0.0
        self.change(name,s,self.command)
        self.hold_since=None;self.hold_time=0.0
        self.previous_time=s['time_s']
        self.braking_since=None
        self.brake_direction=0
        self.brake_slow_since=None
        print('TARGET',name,'distance',distance,'mm; continuous hold 5 s',flush=True)

    def update(self,s):
        if self.controller is None:
            if self.phase=='hover':
                if self.steady(s):self.begin_target(s)
                elif s['time_s']-self.started>10:
                    self.done=True;self.events.append({'stop':'initial hover not established'})
                return 0 if self.done else self.command
            return super().update(s)
        t=s['time_s'];dt=t-self.previous_time;self.previous_time=t
        name,target=self.targets[self.index]
        self.control_history.append((t,-s['distance_mm']))
        while len(self.control_history)>2 and t-self.control_history[0][0]>.3:
            self.control_history.popleft()
        if self.last_control is None:self.last_control=t
        if t-self.last_control>=.2:
            interval=t-self.last_control
            velocity=slope(self.control_history)
            remaining=target-s['distance_mm']
            # The measured fan response takes roughly a second. Restore lift before
            # a descent reaches the target, without the slow command slew used in hover.
            predicted_distance=s['distance_mm']-velocity*.9
            descending=(velocity < -60 and predicted_distance >= target-25)
            ascending=(velocity > 220 and remaining < 25
                       and s['distance_mm']-velocity*.9 <= target+25)
            if (self.braking_since is not None and self.brake_direction>0
                    and velocity < -120 and t-self.braking_since>.3):
                self.braking_since=None
            if self.braking_since is None and (descending or ascending):
                self.braking_since=t
                self.brake_direction=-1 if descending else 1
                self.brake_slow_since=None
                self.controller.integral=0.0
                action='brake_descent' if descending else 'brake_ascent'
                self.events.append(dict(action=action,time_s=t,target=name,
                                        distance_mm=s['distance_mm'],velocity_mm_s=velocity))
                print(action.upper(),name,'ADC',s['adc'],'velocity',round(velocity),flush=True)
            if self.braking_since is not None:
                # Force must oppose velocity, not merely balance weight.
                # Braking opposes the original motion only. A noisy sign reversal
                # must not turn a braking command into a punch the other way.
                if self.brake_direction < 0:
                    desired_down=min(80,max(0,(target-s['distance_mm'])*.8))
                    correction=max(-300,min(1100,(-desired_down-velocity)*5))
                else:
                    correction=-max(0,min(650,velocity*.8))
                self.command=round(self.settings['hover_command_rpm']+correction)
                if velocity*self.brake_direction<=20:
                    if self.brake_slow_since is None:self.brake_slow_since=t
                else:self.brake_slow_since=None
                if (t-self.braking_since>=.6 and self.brake_slow_since is not None
                        and t-self.brake_slow_since>=.4):
                    self.braking_since=None
                    self.controller.integral=0.0
            else:
                requested=self.controller.update(s['distance_mm'],velocity,interval)
                # Let the inner RPM controller run between changes; avoid sensor-noise kicks.
                limit=300*interval
                self.command=round(max(self.command-limit,min(self.command+limit,requested)))
            if s['adc']<1600 and abs(velocity)<100 and not self.relaunch:
                self.relaunch=True;self.relaunch_started=t
                self.events.append(dict(action='relaunch',time_s=t,target=name))
                print('RECOVERY LIFT',name,flush=True)
            if self.relaunch:
                self.command=4900
                if s['adc']>=1650 and velocity>120:
                    self.relaunch=False
                    self.controller.integral=0.0
                    self.braking_since=None
                    self.command=4158
                    print('RECOVERY LIFT ENDED: rising',round(velocity),'mm/s',flush=True)
            self.last_control=t
        # Assess drift over a short window rather than individual noisy derivatives.
        self.history.append(s.copy())
        while len(self.history)>2 and t-self.history[0]['time_s']>.5:
            self.history.popleft()
        drift=abs(slope([(x['time_s'],x['distance_mm']) for x in self.history]))
        lower,upper={'top':(2500,3200),'bottom':(1700,2100),'middle':(2250,2450)}[name]
        inside=lower<=s['adc']<=upper
        if inside:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
        else:
            self.hold_since=None;self.hold_time=0.0
        if self.hold_time>=5:
            self.results.append(dict(target=name,hold_seconds=self.hold_time,end_s=t,
                                     adc=s['adc'],distance_mm=s['distance_mm']))
            print('HOLD COMPLETE',self.results[-1],flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.begin_target(s)
        return self.command


def run(plan,label):
    path=ROOT/'build/fan_logs'/('motion_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    path.parent.mkdir(exist_ok=True,parents=True)
    fd=os.open('/dev/ttyACM0',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    start=last_data=last_send=time.monotonic();pending=b'';stamp=None;t=0.0
    request=0;last_print=0;outcome='interrupted';motion=Motion();calibration=read_calibration()
    fields=['time_s','mcu_us','raw','adc','distance_mm','velocity_mm_s','acceleration_mm_s2','rpm','target','duty','band','stop','request','phase']
    def send(value):os.write(fd,('r%d\n'%value).encode() if value else b'x')
    try:
        fcntl.ioctl(fd,termios.TIOCEXCL)
        a=termios.tcgetattr(fd);a[0]=a[1]=a[3]=0;a[2]=termios.CS8|termios.CREAD|termios.CLOCAL
        a[4]=a[5]=termios.B115200;a[6][termios.VMIN]=a[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,a);termios.tcflush(fd,termios.TCIFLUSH);send(0)
        print('LOG',path.with_suffix('.csv'),flush=True)
        with path.with_suffix('.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
            while True:
                now=time.monotonic()
                if now-start>getattr(plan,'run_limit',55):outcome='host time limit';break
                if now-last_data>.5:outcome='telemetry timeout';break
                if request and now-last_send>.1:send(request);last_send=now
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
                    if next_request!=request:
                        request=next_request;send(request);last_send=now
                    s['request']=request;s['phase']=plan.phase;writer.writerow(s);f.flush()
                    if now-last_print>=.5:
                        print('%s | ADC %d | RPM %d -> %d | v %.0f mm/s | Hold %.1f / 5 s'%(plan.phase,s['adc'],s['rpm'],request,motion.velocity,getattr(plan,'hold_time',0)),flush=True)
                        last_print=now
                    if s['stop']:return
                    if plan.done:outcome='complete';return
    except KeyboardInterrupt:
        outcome='interrupted; stop sent'
    finally:
        try:send(0)
        finally:
            fcntl.ioctl(fd,termios.TIOCNXCL);os.close(fd)
        path.with_suffix('.json').write_text(json.dumps({'outcome':outcome,'events':getattr(plan,'events',[]),'probes':getattr(plan,'probes',[]),'results':getattr(plan,'results',[]),'settings':getattr(plan,'settings',{})},indent=2)+'\n')
        print('STOPPED:',outcome,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['fan','identify','sequence'])
    args=parser.parse_args()
    run({'fan':FanSteps,'identify':Identify,'sequence':HoverSequence}[args.mode](),args.mode)
