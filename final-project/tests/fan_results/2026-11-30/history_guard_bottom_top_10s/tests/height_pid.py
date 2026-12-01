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
