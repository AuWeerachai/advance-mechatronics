"""Ball-height PID. Output is requested fan RPM; upward motion is positive."""


class HeightPID:
    def __init__(self,kp,ki,kd,hover_rpm=4158,rise_rate=0):
        self.kp=kp;self.ki=ki;self.kd=kd;self.hover_rpm=hover_rpm
        self.rise_rate=rise_rate
        self.integral=0.;self.command=0
        self.p=self.i=self.d=0.
        self.rising_d_only=False
        self.integral_rise_reset_mm=0.0
        self.integral_rise_anchor=None
        self.motion_resets=0
        self.integral_limit=None

    def resetIntegral(self):
        self.integral=0.0
        self.i=0.0

    def update(self,target,position,velocity,measured_rpm,dt,integrate=True):
        if self.integral_rise_reset_mm>0:
            if self.integral_rise_anchor is None or position<self.integral_rise_anchor:
                self.integral_rise_anchor=position
            if position-self.integral_rise_anchor>=self.integral_rise_reset_mm:
                if self.integral>0:
                    self.resetIntegral()
                    self.motion_resets+=1
                self.integral_rise_anchor=position
        error=target-position
        self.p=self.kp*error
        self.d=-self.kd*velocity  # D on measured motion: no setpoint derivative kick.
        if self.rising_d_only:
            self.d=min(0,self.d)
        change=self.ki*error*dt
        if not integrate:change=0
        lag=self.command-measured_rpm
        if abs(lag)>250 and change*lag>0:change=0
        candidate=self.integral+change
        if self.integral_limit is not None:
            candidate=max(-self.integral_limit,min(self.integral_limit,candidate))
        output=self.hover_rpm+self.p+candidate+self.d
        upper=min(6400,self.command+self.rise_rate*dt) if self.rise_rate>0 else 6400
        if not ((output>upper and change>0) or (output<0 and change<0)):
            self.integral=candidate
        if self.ki==0:self.integral=0
        self.i=self.integral
        self.command=round(max(0,min(upper,self.hover_rpm+self.p+self.i+self.d)))
        return self.command


class DerivativeFilter:
    """Short median rejection followed by a first-order measured derivative."""
    def __init__(self,time_constant=.03,median_samples=3):
        from collections import deque
        self.samples=deque(maxlen=median_samples)
        self.time_constant=time_constant
        self.position=None;self.velocity=0.0

    def update(self,position,dt):
        self.samples.append(position)
        measurement=sorted(self.samples)[len(self.samples)//2]
        if self.position is None:
            self.position=measurement
            return
        derivative=(measurement-self.position)/dt
        self.velocity+=dt/(self.time_constant+dt)*(derivative-self.velocity)
        self.position=measurement


class CenterBoost:
    """Optional short RPM pulse when a below-center reading stops moving.

    The caller must disable this during an ambiguous sensor reading. This is
    a test-only assist; the normal PID resumes after each bounded pulse.
    """
    def __init__(self,rpm=0,duration=.15):
        from collections import deque
        self.rpm=rpm
        self.duration=duration
        self.wait_seconds=1.0
        self.cooldown_seconds=1.0
        self.window_seconds=.5
        self.minimum_error_adc=10
        self.maximum_still_speed_adc=20
        self.samples=deque()
        self.still_since=None
        self.pulse_until=None
        self.cooldown_until=0
        self.events=[]

    def update(self,t,adc,target_adc,allowed):
        if not allowed or self.rpm==0:
            if self.pulse_until is not None:
                self.events.append(dict(time_s=t,event='center_boost_end',reason='disabled'))
                self.cooldown_until=t+self.cooldown_seconds
            self.pulse_until=None
            self.still_since=None
            self.samples.clear()
            return 0
        self.samples.append((t,adc))
        while self.samples and t-self.samples[0][0]>self.window_seconds+.000001:
            self.samples.popleft()
        elapsed=t-self.samples[0][0]
        mean_adc=sum(sample[1] for sample in self.samples)/len(self.samples)
        error=target_adc-mean_adc
        # Regression over the short window rejects single-sample slope spikes.
        mean_t=sum(sample[0]-t for sample in self.samples)/len(self.samples)
        denominator=sum((sample[0]-t-mean_t)**2 for sample in self.samples)
        speed=(sum((sample[0]-t-mean_t)*(sample[1]-mean_adc) for sample in self.samples)
               /denominator if denominator>0 else 0)
        if self.pulse_until is not None:
            if t>=self.pulse_until or error<=0 or speed>self.maximum_still_speed_adc:
                self.events.append(dict(time_s=t,event='center_boost_end',adc=adc))
                self.pulse_until=None
                self.cooldown_until=t+self.cooldown_seconds
                self.still_since=None
                return 0
            return self.rpm
        if (elapsed>=self.window_seconds-.025 and error>=self.minimum_error_adc
                and abs(speed)<=self.maximum_still_speed_adc and t>=self.cooldown_until):
            if self.still_since is None:self.still_since=t
            if t-self.still_since>=self.wait_seconds:
                self.pulse_until=t+self.duration
                self.still_since=None
                self.events.append(dict(time_s=t,event='center_boost_start',adc=adc,
                                        error_adc=error,extra_rpm=self.rpm))
                return self.rpm
        else:self.still_since=None
        return 0
