"""Run a bounded, logged height-PID trial with explicit fixed gains."""
import argparse
from height_pid import HeightPID, DerivativeFilter
from motion_lab import run, HoverSequence
from tune_ball_hover import ball_distance, read_calibration

TARGETS={'bottom':(565,1700,2100),
         'middle':(ball_distance(2380,read_calibration()),2250,2450),
         'top':(239,2500,3200)}


class PIDTrial:
    def __init__(self,kp,ki,kd,targets=('bottom',),run_limit=40,hold_seconds=5,hover_rpm=4158,control_interval=.02,median_samples=1,setpoint_rate=0,rise_rate=0):
        self.settings=dict(kp=kp,ki=ki,kd=kd,hover_rpm=hover_rpm,control_interval_s=control_interval,
                           targets=list(targets),derivative_filter_s=.03,hold_seconds=hold_seconds)
        self.settings['target_distances_mm']={name:TARGETS[name][0] for name in targets}
        self.settings['host_median_samples']=median_samples
        self.settings['setpoint_rate_mm_s']=setpoint_rate
        self.settings['rpm_rise_rate_per_s']=rise_rate
        self.settings['reset_integral_on_target_change']=True
        self.setpoint_rate=setpoint_rate
        self.reference=None
        self.pid=HeightPID(kp,ki,kd,hover_rpm,rise_rate)
        self.control_interval=control_interval
        self.motion=DerivativeFilter(.03,median_samples)
        self.targets=list(targets);self.index=0;self.phase='rest';self.done=False
        self.required_hold=hold_seconds
        self.run_limit=run_limit;self.command=0;self.last_time=None;self.last_control=None
        self.hold_since=None;self.hold_time=0;self.results=[];self.events=[];self.diagnostics={}
        self.failure=None
        self.top_gains=None
        self.next_gains=None

    def update(self,s):
        t=s['time_s']
        if self.phase=='rest':
            if t<2 or s['rpm']!=0:return 0
            self.phase=self.targets[0];self.last_time=t-.02;self.last_control=t-self.control_interval
            print('PID GAINS',self.settings,flush=True)
        dt=t-self.last_time;self.last_time=t
        if dt<=0:return self.command
        # Stop a failed approach before the Sharp reading can fold near the tube top.
        ceiling=3200 if self.targets[self.index]=='top' else 3100
        if s['adc']>=ceiling:
            self.failure='upper sensor limit reached during '+self.phase
            self.done=True
            return 0
        self.motion.update(-s['distance_mm'],dt)
        distance,lo,hi=TARGETS[self.targets[self.index]]
        if self.reference is None:self.reference=self.motion.position
        if self.setpoint_rate>0:
            change=max(-self.setpoint_rate*dt,min(self.setpoint_rate*dt,-distance-self.reference))
            self.reference+=change
        else:self.reference=-distance
        if t-self.last_control>=self.control_interval-0.000001:
            self.command=self.pid.update(self.reference,self.motion.position,self.motion.velocity,
                                         s['rpm'],t-self.last_control)
            self.last_control=t
        if abs(self.reference+distance)<0.001 and lo<=s['adc']<=hi:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
        else:self.hold_since=None;self.hold_time=0
        self.diagnostics=dict(phase=self.targets[self.index],target_distance_mm=distance,estimated_distance_mm=-self.motion.position,
                              reference_distance_mm=-self.reference,
                              control_velocity_mm_s=self.motion.velocity,p_rpm=self.pid.p,
                              i_rpm=self.pid.i,d_rpm=self.pid.d,hold_s=self.hold_time)
        if self.hold_time>=self.required_hold:
            result=dict(target=self.phase,hold_seconds=self.hold_time,end_s=t,adc=s['adc'])
            self.results.append(result);print('HOLD COMPLETE',result,flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.events.append(dict(time_s=t,event='reset_integral',
                                    previous_target=self.phase,next_target=self.targets[self.index],
                                    previous_integral_rpm=self.pid.integral))
            self.pid.resetIntegral()
            self.phase=self.targets[self.index];self.hold_since=None;self.hold_time=0
            if self.next_gains is not None:
                self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.next_gains
            if self.phase=='top' and self.top_gains is not None:
                self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.top_gains
            print('TARGET',self.phase,flush=True)
        return self.command


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller',choices=['pid','velocity'],default='pid')
    parser.add_argument('--kp',type=float)
    parser.add_argument('--ki',type=float,default=0)
    parser.add_argument('--kd',type=float)
    parser.add_argument('--targets',nargs='+',choices=list(TARGETS),default=['bottom'])
    parser.add_argument('--seconds',type=int,default=40)
    parser.add_argument('--hold-seconds',type=float,default=5)
    parser.add_argument('--hover-rpm',type=float,default=4158)
    parser.add_argument('--control-interval',type=float,default=.02)
    parser.add_argument('--median-samples',type=int,choices=[1,3],default=1)
    parser.add_argument('--setpoint-rate',type=float,default=0)
    parser.add_argument('--rise-rate',type=float,default=0)
    parser.add_argument('--fan-feedback-gain',type=float,default=0)
    parser.add_argument('--top-gains',type=float,nargs=4,metavar=('P','I','D','HOVER_RPM'))
    parser.add_argument('--next-gains',type=float,nargs=4,metavar=('P','I','D','HOVER_RPM'))
    parser.add_argument('--rising-d-only',action='store_true')
    parser.add_argument('--integral-rise-reset-mm',type=float,default=0)
    a=parser.parse_args()
    if not (0<a.seconds<=110):parser.error('Trial must be between 1 and 110 seconds')
    if a.control_interval<.02:parser.error('Telemetry arrives every 20 ms')
    if a.setpoint_rate<0:parser.error('Setpoint rate must be nonnegative')
    if a.rise_rate<0:parser.error('RPM rise rate must be nonnegative')
    if not 0<=a.fan_feedback_gain<=3:parser.error('Fan feedback gain must be from 0 to 3')
    if a.controller=='velocity':
        plan=HoverSequence()
        plan.targets=[(name,TARGETS[name][0]) for name in a.targets]
        plan.run_limit=a.seconds
        plan.required_hold=a.hold_seconds
        plan.reset_integral_on_target_change=True
        plan.settings['reset_integral_on_target_change']=True
    else:
        if a.kp is None or a.kd is None:parser.error('PID requires --kp and --kd')
        plan=PIDTrial(a.kp,a.ki,a.kd,a.targets,a.seconds,a.hold_seconds,a.hover_rpm,a.control_interval,a.median_samples,a.setpoint_rate,a.rise_rate)
        plan.top_gains=a.top_gains
        plan.next_gains=a.next_gains
        plan.settings['next_gains']=a.next_gains
        plan.pid.rising_d_only=a.rising_d_only
        plan.pid.integral_rise_reset_mm=a.integral_rise_reset_mm
        plan.settings['integral_rise_reset_mm']=a.integral_rise_reset_mm
        plan.settings['rising_d_only']=a.rising_d_only
        plan.settings['top_gains']=a.top_gains
    plan.fan_feedback_gain=a.fan_feedback_gain
    plan.settings['fan_feedback_gain']=a.fan_feedback_gain
    run(plan,a.controller)
