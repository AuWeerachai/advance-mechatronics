"""Run a bounded, logged height-PID trial with explicit fixed gains."""
import argparse
from height_pid import HeightPID, DerivativeFilter, CenterBoost
from motion_lab import run, HoverSequence, FanSteps, SensorScan, ZoneScan, stop_only
from tune_ball_hover import ball_distance, read_calibration
from ball_zone import (UpwardDipGuard, MIDDLE_RETURN_TARGET_ADC,
                       MIDDLE_RECOVERY_RPM_REDUCTION_PER_SECOND,
                       MIDDLE_RECOVERY_MAX_RPM_REDUCTION, MIDDLE_REAPPROACH_MM_PER_SECOND)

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
        self.keep_integral=False
        self.brake_dip=False
        self.recent_adc=[]
        self.brake_until=0
        self.last_brake=-10
        self.braked_for_target=False
        self.top_hold_gains=None
        self.top_holding=False
        self.top_slow_since=None
        self.aware_dip=False
        self.dip_guard=UpwardDipGuard()
        self.calibration=read_calibration()
        self.target_settings=dict(TARGETS)
        self.extra_fields=['guard_active','control_adc','mean_adc','target_adc','center_error_adc','center_boost_rpm']
        self.center_boost=CenterBoost()
        self.center_targets=[]
        self.center_tolerance_adc=25
        self.center_window_seconds=0.2
        self.center_history=[]
        self.target_adc=dict(zip(['bottom','middle','top'],[point[0] for point in self.calibration]))
        self.bottom_rpm_history=[]
        self.bottom_hold_rpm=None
        self.middle_reapproach=False
        self.middle_setpoint_rate=0
        self.catch_bottom_adc=0
        self.bottom_caught=False
        self.catch_middle_adc=0
        self.middle_caught=False
        self.middle_integral_limit=None
        self.default_integral_limit=None
        self.center_hold_fraction=1.0
        self.hold_samples=[]
        self.repair_approach=False
        self.bottom_return_since=None
        self.bottom_rise_since=None
        self.bottom_motion_samples=[]
        self.bottom_rise_peak=None

    def update(self,s):
        t=s['time_s']
        if self.phase=='rest':
            if t<2 or s['rpm']!=0:return 0
            self.phase=self.targets[0];self.last_time=t-.02;self.last_control=t-self.control_interval
            print('PID GAINS',self.settings,flush=True)
        dt=t-self.last_time;self.last_time=t
        if dt<=0:return self.command
        if self.phase=='bottom':
            self.bottom_rpm_history.append((t,s['rpm']))
            self.bottom_rpm_history=[sample for sample in self.bottom_rpm_history if t-sample[0]<=1.0]
        # Stop a failed approach before the Sharp reading can fold near the tube top.
        ceiling=3100
        if s['adc']>=ceiling:
            self.failure='upper sensor limit reached during '+self.phase
            self.done=True
            return 0
        control_adc=s['adc']
        guarding=False
        if self.aware_dip and self.phase in ('middle','top'):
            count=len(self.dip_guard.events)
            control_adc=self.dip_guard.update(t,s['adc'],s['rpm'],self.command,self.phase)
            guarding=self.dip_guard.active
            for event in self.dip_guard.events[count:]:
                self.events.append(event)
                print('SENSOR GUARD',event,flush=True)
                if event['event']=='guard_dip' and self.phase=='middle':
                    self.pid.resetIntegral()
                    self.center_history=[]
                if event['event']=='middle_brake_released':
                    self.motion=DerivativeFilter(self.motion.time_constant,self.motion.samples.maxlen)
                    self.motion.update(-s['distance_mm'],dt)
                    self.motion.velocity=s['velocity_mm_s']
                if event['event']=='middle_lower_reference':
                    self.pid.resetIntegral()
                    self.middle_caught=False
                    self.motion=DerivativeFilter(self.motion.time_constant,self.motion.samples.maxlen)
                    self.motion.update(-s['distance_mm'],dt)
                    self.motion.velocity=s['velocity_mm_s']
                    self.reference=-s['distance_mm']
                    self.middle_reapproach=True
                    self.center_history=[]
                    print('MIDDLE: lower reference recovered; approach center again',flush=True)
                if event['event']=='guard_recovered' and self.top_hold_gains is not None:
                    self.pid.resetIntegral()
                    print('TOP: sensor crossing recovered; retain approach damping until rise slows',flush=True)
            if self.dip_guard.failure:
                self.failure=self.dip_guard.failure
                self.done=True
                return 0
        self.motion.update(-ball_distance(control_adc,self.calibration),dt)
        if self.repair_approach and self.phase=='bottom':
            self.bottom_motion_samples.append((t,s['adc']))
            self.bottom_motion_samples=[row for row in self.bottom_motion_samples if t-row[0]<=0.1]
            launch_adc=sum(row[1] for row in self.bottom_motion_samples)/len(self.bottom_motion_samples)
            if launch_adc<1425:
                self.bottom_rise_peak=None
            elif launch_adc>=1450:
                position=-ball_distance(launch_adc,self.calibration)
                if self.bottom_rise_peak is None:self.bottom_rise_peak=position
                advance=max(0,position-self.bottom_rise_peak)
                self.bottom_rise_peak=max(position,self.bottom_rise_peak)
                if self.pid.integral>0:
                    self.pid.integral=max(0,self.pid.integral-8*advance)
        if self.repair_approach and self.phase=='bottom' and self.bottom_caught:
            if s['adc']<self.catch_bottom_adc-75:
                if self.bottom_return_since is None:self.bottom_return_since=t
                if t-self.bottom_return_since>=0.06:
                    self.bottom_caught=False
                    self.bottom_return_since=None
                    event=dict(time_s=t,event='bottom_launch_rearmed',adc=s['adc'])
                    self.events.append(event)
                    print('BOTTOM CATCH',event,flush=True)
            else:self.bottom_return_since=None
        if self.phase=='bottom' and not self.bottom_caught:
            if s['adc']>=self.catch_bottom_adc:
                if self.bottom_rise_since is None:self.bottom_rise_since=t
            else:self.bottom_rise_since=None
        launch_clear=(not self.repair_approach or self.motion.velocity>=120 or
                      (self.bottom_rise_since is not None and t-self.bottom_rise_since>=0.1) or
                      s['adc']>=self.catch_bottom_adc+100)
        if (self.phase=='bottom' and self.catch_bottom_adc and not self.bottom_caught
                and s['adc']>=self.catch_bottom_adc and launch_clear):
            previous_integral=self.pid.integral
            if not self.repair_approach and self.pid.integral>0:self.pid.resetIntegral()
            self.bottom_caught=True
            event=dict(time_s=t,event='bottom_launch_handoff',adc=s['adc'],
                       previous_integral_rpm=previous_integral)
            self.events.append(event)
            print('BOTTOM CATCH',event,flush=True)
        if (self.repair_approach and self.phase=='middle' and not self.middle_caught
                and not guarding and s['adc']>=self.target_adc['middle']-50):
            previous_integral=self.pid.integral
            learned_rpm=self.bottom_hold_rpm if self.bottom_hold_rpm is not None else self.pid.hover_rpm
            self.pid.integral=min(self.pid.integral,max(0,min(100,learned_rpm-self.pid.hover_rpm)))
            self.middle_caught=True
            event=dict(time_s=t,event='middle_approach_bias',adc=s['adc'],
                       previous_integral_rpm=previous_integral,integral_rpm=self.pid.integral)
            self.events.append(event)
            print('MIDDLE CATCH',event,flush=True)
        if (self.repair_approach and self.phase=='middle' and not guarding
                and s['adc']>=2300 and self.motion.velocity>80):
            learned_rpm=self.bottom_hold_rpm if self.bottom_hold_rpm is not None else self.pid.hover_rpm
            holding_bias=max(0,min(100,learned_rpm-self.pid.hover_rpm))
            if self.pid.integral>holding_bias+100:
                event=dict(time_s=t,event='middle_movement_bias',adc=s['adc'],
                           previous_integral_rpm=self.pid.integral,integral_rpm=holding_bias)
                self.pid.integral=holding_bias
                self.events.append(event)
                print('MIDDLE MOTION',event,flush=True)
        if (self.phase=='middle' and self.catch_middle_adc and not self.middle_caught
                and not guarding and s['adc']>=self.catch_middle_adc):
            previous_integral=self.pid.integral
            if self.pid.integral>0:self.pid.resetIntegral()
            self.middle_caught=True
            event=dict(time_s=t,event='middle_approach_integral_cleared',adc=s['adc'],
                       previous_integral_rpm=previous_integral)
            self.events.append(event)
            print('MIDDLE CATCH',event,flush=True)
        self.recent_adc.append((t,s['adc']))
        self.recent_adc=[x for x in self.recent_adc if t-x[0]<=.25]
        peak=max(x[1] for x in self.recent_adc)
        if (self.brake_dip and self.phase in ('middle','top') and not self.braked_for_target and 2350<=peak<=2500
                and peak-s['adc']>=70 and s['rpm']>=4200):
            self.braked_for_target=True
            self.brake_until=t+.8
            self.last_brake=t
            self.pid.resetIntegral()
            self.events.append(dict(event='brake_adc_dip',time_s=t,peak_adc=peak,adc=s['adc']))
            print('BRAKE SENSOR DIP',peak,s['adc'],flush=True)
        if (t<self.brake_until and t-self.last_brake>=.25
                and s['adc']>=2500 and s['velocity_mm_s']<=150):
            self.brake_until=0
            self.events.append(dict(event='brake_release',time_s=t,adc=s['adc'],velocity=s['velocity_mm_s']))
            print('BRAKE RELEASE',s['adc'],round(s['velocity_mm_s']),flush=True)
            if self.phase=='top' and self.top_hold_gains is not None:
                self.top_holding=True
                self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.top_hold_gains
                self.pid.resetIntegral()
                print('TOP HOLD CONTROL',s['adc'],flush=True)
        distance,lo,hi=self.target_settings[self.targets[self.index]]
        if self.phase=='top' and self.top_hold_gains is not None and not self.top_holding:
            if 2700<=s['adc']<=3000 and abs(s['velocity_mm_s'])<100:
                if self.top_slow_since is None:self.top_slow_since=t
                if t-self.top_slow_since>=.2:
                    self.top_holding=True
                    self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.top_hold_gains
                    self.pid.resetIntegral()
                    self.events.append(dict(event='top_hold_control',time_s=t,adc=s['adc']))
                    print('TOP HOLD CONTROL',s['adc'],flush=True)
            else:self.top_slow_since=None
        if self.reference is None:self.reference=self.motion.position
        reference_rate=self.setpoint_rate
        if self.phase=='middle' and self.middle_setpoint_rate>0:
            reference_rate=self.middle_setpoint_rate
        if self.phase=='middle' and self.middle_reapproach:
            reference_rate=MIDDLE_REAPPROACH_MM_PER_SECOND
        if reference_rate>0:
            change=max(-reference_rate*dt,min(reference_rate*dt,-distance-self.reference))
            self.reference+=change
        else:self.reference=-distance
        if abs(self.reference+distance)<.001:self.middle_reapproach=False
        control_reference=self.reference
        middle_braking=guarding and self.phase=='middle' and self.dip_guard.middle_braking
        if guarding and self.phase=='middle' and not middle_braking:
            control_reference=-ball_distance(MIDDLE_RETURN_TARGET_ADC,self.calibration)
        control_velocity=self.motion.velocity
        if guarding and (self.phase=='top' or middle_braking):
            # In the suspected upward fold, a falling ADC is not evidence of
            # falling motion. Retain a braking cue from its change magnitude.
            # This is an estimate during ambiguity, not calibrated velocity.
            control_velocity=max(control_velocity,abs(s['velocity_mm_s']))
        event_count=len(self.center_boost.events)
        boost=self.center_boost.update(t,s['adc'],self.target_adc[self.phase],
                                      allowed=self.phase=='middle' and not guarding and lo<=s['adc']<=hi)
        for event in self.center_boost.events[event_count:]:
            self.events.append(event)
            print('CENTER BOOST',event,flush=True)
        if t-self.last_control>=self.control_interval-0.000001:
            self.pid.integral_limit=(self.middle_integral_limit
                                     if self.phase=='middle' and self.middle_integral_limit is not None
                                     else self.default_integral_limit)
            if self.repair_approach and self.phase=='top' and not self.top_holding:
                self.pid.integral_limit=max(self.pid.integral_limit,1000)
            if self.repair_approach and self.phase=='bottom' and not self.bottom_caught:
                self.pid.integral_limit=max(self.pid.integral_limit,750)
            if t<self.brake_until:
                self.command=3700
            else:
                self.command=self.pid.update(control_reference,self.motion.position,control_velocity,
                                             s['rpm'],t-self.last_control,integrate=(not guarding and boost==0) or
                                             (guarding and self.phase=='top' and abs(s['velocity_mm_s'])<60))
                if guarding:
                    if middle_braking:
                        hover_limit=self.bottom_hold_rpm if self.bottom_hold_rpm is not None else self.pid.hover_rpm
                        self.command=round(hover_limit-75)
                    guard_limit=self.dip_guard.command_limit
                    if self.phase=='top':
                        guard_limit+=min(500,80*(t-self.dip_guard.started))
                    self.command=min(self.command,round(guard_limit))
                    self.pid.command=self.command
                elif boost>0:
                    self.command=min(6400,self.command+boost)
                    self.pid.command=self.command
            self.last_control=t
        hold_ready=self.phase!='top' or self.top_hold_gains is None or self.top_holding
        self.center_history.append((t,s['adc']))
        self.center_history=[sample for sample in self.center_history
                             if t-sample[0]<=self.center_window_seconds+0.000001]
        mean_adc=sum(sample[1] for sample in self.center_history)/len(self.center_history)
        center_error=mean_adc-self.target_adc[self.phase]
        centered=True
        if self.phase in self.center_targets:
            centered=(t-self.center_history[0][0]>=self.center_window_seconds-0.025
                      and abs(center_error)<=self.center_tolerance_adc)
        accepted=(hold_ready and centered and not guarding and boost==0
                  and abs(self.reference+distance)<0.001 and lo<=s['adc']<=hi)
        hold_passed=False
        accepted_fraction=1.0 if accepted else 0.0
        if self.phase in self.center_targets and self.center_hold_fraction<1:
            if (guarding and not middle_braking) or not hold_ready:
                self.hold_since=None
                self.hold_samples=[]
            if self.hold_since is None and accepted:self.hold_since=t
            if self.hold_since is not None:
                self.hold_samples.append((t-dt,t,accepted))
                start=max(self.hold_since,t-self.required_hold)
                self.hold_samples=[row for row in self.hold_samples if row[1]>start]
                elapsed=t-start
                valid_time=sum(max(0,end-max(begin,start)) for begin,end,valid in self.hold_samples if valid)
                accepted_fraction=valid_time/elapsed if elapsed>0 else 0
                self.hold_time=min(self.required_hold,t-self.hold_since)
                hold_passed=(t-self.hold_since>=self.required_hold and accepted
                             and accepted_fraction>=self.center_hold_fraction)
            else:self.hold_time=0
        elif accepted:
            if self.hold_since is None:self.hold_since=t
            self.hold_time=t-self.hold_since
            hold_passed=self.hold_time>=self.required_hold
        else:self.hold_since=None;self.hold_time=0
        self.diagnostics=dict(phase=self.targets[self.index],target_distance_mm=distance,estimated_distance_mm=-self.motion.position,
                              reference_distance_mm=-control_reference,
                              control_velocity_mm_s=control_velocity,p_rpm=self.pid.p,
                              i_rpm=self.pid.i,d_rpm=self.pid.d,hold_s=self.hold_time,
                              guard_active=int(guarding),control_adc=control_adc,
                              mean_adc=mean_adc,target_adc=self.target_adc[self.phase],center_error_adc=center_error,
                              center_boost_rpm=boost)
        if hold_passed and self.phase=='bottom':
            hold_passed=abs(center_error)<=25 and abs(s['velocity_mm_s'])<40
        if hold_passed:
            result=dict(target=self.phase,hold_seconds=self.hold_time,end_s=t,adc=s['adc'],
                        accepted_fraction=accepted_fraction)
            if self.phase=='bottom':
                self.bottom_hold_rpm=round(sum(sample[1] for sample in self.bottom_rpm_history)/len(self.bottom_rpm_history))
                result['measured_hold_rpm']=self.bottom_hold_rpm
                self.dip_guard.middle_min_rpm=self.bottom_hold_rpm-100
            self.results.append(result);print('HOLD COMPLETE',result,flush=True)
            self.index+=1
            if self.index==len(self.targets):self.done=True;return 0
            self.events.append(dict(time_s=t,event='keep_integral' if self.keep_integral else 'reset_integral',
                                    previous_target=self.phase,next_target=self.targets[self.index],
                                    previous_integral_rpm=self.pid.integral))
            if not self.keep_integral:self.pid.resetIntegral()
            if (self.aware_dip and self.phase=='middle' and 'middle' in self.center_targets
                    and self.targets[self.index]=='top'):
                self.dip_guard.leaveMiddle(t,mean_adc,s['rpm'])
                self.events.append(self.dip_guard.events[-1])
            self.phase=self.targets[self.index];self.hold_since=None;self.hold_time=0
            self.center_history=[]
            self.hold_samples=[]
            self.braked_for_target=False
            if self.next_gains is not None:
                self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.next_gains
            if self.phase=='top' and self.top_gains is not None:
                self.pid.kp,self.pid.ki,self.pid.kd,self.pid.hover_rpm=self.top_gains
            print('TARGET',self.phase,flush=True)
        return self.command


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stop',action='store_true')
    parser.add_argument('--controller',choices=['pid','velocity','fan-steps','sensor-scan','zone-scan'],default='pid')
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
    parser.add_argument('--top-hold-gains',type=float,nargs=4,metavar=('P','I','D','HOVER_RPM'))
    parser.add_argument('--next-gains',type=float,nargs=4,metavar=('P','I','D','HOVER_RPM'))
    parser.add_argument('--rising-d-only',action='store_true')
    parser.add_argument('--integral-rise-reset-mm',type=float,default=0)
    parser.add_argument('--derivative-filter',type=float,default=.03)
    parser.add_argument('--integral-limit',type=float)
    parser.add_argument('--keep-integral',action='store_true')
    parser.add_argument('--brake-dip',action='store_true')
    parser.add_argument('--aware-dip',action='store_true')
    parser.add_argument('--center-targets',nargs='+',choices=list(TARGETS),default=[])
    parser.add_argument('--center-tolerance-adc',type=float,default=25)
    parser.add_argument('--center-boost-rpm',type=int,default=0)
    parser.add_argument('--center-boost-duration',type=float,default=.15)
    parser.add_argument('--middle-target-adc',type=int)
    parser.add_argument('--middle-setpoint-rate',type=float,default=0)
    parser.add_argument('--catch-bottom-adc',type=int,default=0)
    parser.add_argument('--catch-middle-adc',type=int,default=0)
    parser.add_argument('--middle-integral-limit',type=float)
    parser.add_argument('--center-hold-fraction',type=float,default=1.0)
    parser.add_argument('--repair-approach',action='store_true')
    a=parser.parse_args()
    if a.stop:
        stop_only()
        raise SystemExit(0)
    if not (0<a.seconds<=110):parser.error('Trial must be between 1 and 110 seconds')
    if a.control_interval<.02:parser.error('Telemetry arrives every 20 ms')
    if a.setpoint_rate<0:parser.error('Setpoint rate must be nonnegative')
    if a.middle_setpoint_rate<0:parser.error('Middle setpoint rate must be nonnegative')
    if a.middle_integral_limit is not None and a.middle_integral_limit<=0:parser.error('Middle integral limit must be positive')
    if not 0<a.center_hold_fraction<=1:parser.error('Hold fraction must be above zero and at most one')
    if a.rise_rate<0:parser.error('RPM rise rate must be nonnegative')
    if a.aware_dip and a.brake_dip:parser.error('Use the history guard or the old timed brake, not both')
    if a.center_tolerance_adc<=0:parser.error('Center tolerance must be positive')
    if not 0<=a.center_boost_rpm<=200:parser.error('Test boost must be between 0 and 200 RPM')
    if not 0<a.center_boost_duration<=.3:parser.error('Test boost duration must be above zero and at most 0.3 seconds')
    if a.center_boost_rpm and not a.aware_dip:parser.error('Center boost requires the sensor guard')
    if a.catch_bottom_adc and not 1450<=a.catch_bottom_adc<=1900:parser.error('Bottom catch must be 1450–1900 ADC, or zero to disable')
    if a.catch_middle_adc and not 2100<=a.catch_middle_adc<=2350:parser.error('Middle catch must be 2100–2350 ADC, or zero to disable')
    if a.middle_target_adc is not None:
        if a.controller!='pid':parser.error('Middle target adjustment requires the PID test')
        if not 2250<=a.middle_target_adc<=2450:parser.error('Middle target must stay within the current middle band')
    if not 0<=a.fan_feedback_gain<=3:parser.error('Fan feedback gain must be from 0 to 3')
    if a.controller=='zone-scan':
        plan=ZoneScan(a.seconds)
    elif a.controller=='sensor-scan':
        plan=SensorScan(a.seconds)
    elif a.controller=='fan-steps':
        plan=FanSteps()
        plan.run_limit=25
        plan.settings={'schedule':plan.schedule}
    elif a.controller=='velocity':
        plan=HoverSequence()
        plan.targets=[(name,TARGETS[name][0]) for name in a.targets]
        plan.run_limit=a.seconds
        plan.required_hold=a.hold_seconds
        plan.reset_integral_on_target_change=True
        plan.settings['reset_integral_on_target_change']=True
    else:
        if a.kp is None or a.kd is None:parser.error('PID requires --kp and --kd')
        plan=PIDTrial(a.kp,a.ki,a.kd,a.targets,a.seconds,a.hold_seconds,a.hover_rpm,a.control_interval,a.median_samples,a.setpoint_rate,a.rise_rate)
        plan.catch_bottom_adc=a.catch_bottom_adc
        plan.repair_approach=a.repair_approach
        plan.dip_guard.early_middle_brake=a.repair_approach
        plan.settings['repair_approach']=a.repair_approach
        plan.catch_middle_adc=a.catch_middle_adc
        plan.settings['catch_middle_adc']=a.catch_middle_adc
        plan.middle_setpoint_rate=a.middle_setpoint_rate
        plan.settings['middle_setpoint_rate_mm_s']=a.middle_setpoint_rate
        plan.settings['catch_bottom_adc']=a.catch_bottom_adc
        if a.middle_target_adc is not None:
            distance=ball_distance(a.middle_target_adc,plan.calibration)
            plan.target_settings['middle']=(distance,2250,2450)
            plan.target_adc['middle']=a.middle_target_adc
            plan.settings['target_distances_mm']['middle']=distance
        plan.settings['target_adc']=plan.target_adc.copy()
        plan.top_gains=a.top_gains
        plan.top_hold_gains=a.top_hold_gains
        plan.settings['top_hold_gains']=a.top_hold_gains
        plan.next_gains=a.next_gains
        plan.keep_integral=a.keep_integral
        plan.brake_dip=a.brake_dip
        plan.aware_dip=a.aware_dip
        plan.center_targets=a.center_targets
        plan.center_tolerance_adc=a.center_tolerance_adc
        plan.center_boost=CenterBoost(a.center_boost_rpm,a.center_boost_duration)
        plan.settings['center_boost']={key:getattr(plan.center_boost,key) for key in
                                      ['rpm','duration','wait_seconds','cooldown_seconds','window_seconds',
                                       'minimum_error_adc','maximum_still_speed_adc']}
        plan.settings['center_targets']=a.center_targets
        plan.settings['center_tolerance_adc']=a.center_tolerance_adc
        plan.settings['center_window_seconds']=plan.center_window_seconds
        plan.settings['history_dip_guard']=a.aware_dip
        plan.settings['brake_sensor_dip']=a.brake_dip
        plan.settings['reset_integral_on_target_change']=not a.keep_integral
        plan.settings['next_gains']=a.next_gains
        plan.pid.rising_d_only=a.rising_d_only
        plan.pid.integral_rise_reset_mm=a.integral_rise_reset_mm
        plan.motion.time_constant=a.derivative_filter
        plan.pid.integral_limit=a.integral_limit
        plan.default_integral_limit=a.integral_limit
        plan.middle_integral_limit=a.middle_integral_limit
        plan.center_hold_fraction=a.center_hold_fraction
        plan.settings['center_hold_fraction']=a.center_hold_fraction
        plan.settings['middle_integral_limit_rpm']=a.middle_integral_limit
        plan.settings['derivative_filter_s']=a.derivative_filter
        plan.settings['integral_limit_rpm']=a.integral_limit
        plan.settings['integral_rise_reset_mm']=a.integral_rise_reset_mm
        plan.settings['rising_d_only']=a.rising_d_only
        plan.settings['top_gains']=a.top_gains
    plan.fan_feedback_gain=a.fan_feedback_gain
    plan.settings['fan_feedback_gain']=a.fan_feedback_gain
    run(plan,a.controller)
