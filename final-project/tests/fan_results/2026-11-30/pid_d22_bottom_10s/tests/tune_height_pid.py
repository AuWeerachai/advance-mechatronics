"""Run a bounded, logged height-PID trial with explicit fixed gains."""
import argparse
from height_pid import HeightPID, DerivativeFilter
from motion_lab import run

TARGETS={'bottom':(565,1700,2100),'middle':(403,2250,2450),'top':(239,2500,3200)}


class PIDTrial:
    def __init__(self,kp,ki,kd,targets=('bottom',),run_limit=40,hold_seconds=5):
        self.settings=dict(kp=kp,ki=ki,kd=kd,hover_rpm=4158,control_interval_s=.05,
                           targets=list(targets),derivative_filter_s=.03,hold_seconds=hold_seconds)
        self.pid=HeightPID(kp,ki,kd)
        self.motion=DerivativeFilter(.03)
        self.targets=list(targets);self.index=0;self.phase='rest';self.done=False
        self.required_hold=hold_seconds
        self.run_limit=run_limit;self.command=0;self.last_time=None;self.last_control=None
        self.hold_since=None;self.hold_time=0;self.results=[];self.events=[];self.diagnostics={}

    def update(self,s):
        t=s['time_s']
        if self.phase=='rest':
            if t<2 or s['rpm']!=0:return 0
            self.phase=self.targets[0];self.last_time=t-.02;self.last_control=t-.05
            print('PID GAINS',self.settings,flush=True)
        dt=t-self.last_time;self.last_time=t
        if dt<=0:return self.command
        self.motion.update(-s['distance_mm'],dt)
        distance,lo,hi=TARGETS[self.targets[self.index]]
        if t-self.last_control>=.05:
            self.command=self.pid.update(-distance,self.motion.position,self.motion.velocity,
                                         s['rpm'],t-self.last_control)
            self.last_control=t
        if lo<=s['adc']<=hi:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
        else:self.hold_since=None;self.hold_time=0
        self.diagnostics=dict(target_distance_mm=distance,estimated_distance_mm=-self.motion.position,
                              control_velocity_mm_s=self.motion.velocity,p_rpm=self.pid.p,
                              i_rpm=self.pid.i,d_rpm=self.pid.d,hold_s=self.hold_time)
        if self.hold_time>=self.required_hold:
            result=dict(target=self.phase,hold_seconds=self.hold_time,end_s=t,adc=s['adc'])
            self.results.append(result);print('HOLD COMPLETE',result,flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.phase=self.targets[self.index];self.hold_since=None;self.hold_time=0
            print('TARGET',self.phase,flush=True)
        return self.command


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kp',type=float,required=True)
    parser.add_argument('--ki',type=float,default=0)
    parser.add_argument('--kd',type=float,required=True)
    parser.add_argument('--targets',nargs='+',choices=list(TARGETS),default=['bottom'])
    parser.add_argument('--seconds',type=int,default=40)
    parser.add_argument('--hold-seconds',type=float,default=5)
    a=parser.parse_args()
    if not (0<a.seconds<=110):parser.error('Trial must be between 1 and 110 seconds')
    run(PIDTrial(a.kp,a.ki,a.kd,a.targets,a.seconds,a.hold_seconds),'pid')
