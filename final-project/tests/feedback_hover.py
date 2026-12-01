"""Continuous height/velocity feedback for bench evaluation; no launch recipe."""
from collections import deque
import math


def clamp(value, low, high):
    return max(low, min(high, value))


class MotionEstimate:
    def __init__(self):
        self.samples=deque(maxlen=3)
        self.position=None
        self.velocity=0.0

    def update(self, position, dt):
        self.samples.append(position)
        measured=sorted(self.samples)[len(self.samples)//2]
        if self.position is None:
            self.position=measured
            return
        predicted=self.position+self.velocity*dt
        residual=measured-predicted
        # Position and velocity are estimated together; do not differentiate
        # each noisy ADC reading independently.
        self.position=predicted+.35*residual
        self.velocity+=.060*residual/dt


class HeightFeedback:
    def __init__(self, hover_rpm=4158, position_gain=.6, velocity_gain=1.2,
                 integral_gain=1.0, maximum_speed=150, requested_acceleration=100):
        self.hover_rpm=hover_rpm
        self.position_gain=position_gain
        self.velocity_gain=velocity_gain
        self.integral_gain=integral_gain
        self.maximum_speed=maximum_speed
        self.requested_acceleration=requested_acceleration
        self.bias=0.0
        self.command=0
        self.desired_velocity=0.0
        self.target_transition=False

    def update(self, target, position, velocity, measured_rpm, dt):
        # Upward position and velocity are positive.
        error=target-position
        requested_velocity=clamp(self.position_gain*error,
                                  -self.maximum_speed,self.maximum_speed)
        # A new target must not demand full travel speed in one update.
        # The measured velocity feedback still reacts immediately to motion.
        if self.target_transition and requested_velocity>self.desired_velocity:
            self.desired_velocity=min(requested_velocity,
                                      self.desired_velocity+self.requested_acceleration*dt)
            if self.desired_velocity==requested_velocity:self.target_transition=False
        else:
            self.desired_velocity=requested_velocity
            self.target_transition=False
        speed_error=self.desired_velocity-velocity
        change=self.integral_gain*speed_error*dt
        # Do not wind up while an earlier command is still being delivered.
        # Corrections that oppose the accumulated demand remain available.
        lag=self.command-measured_rpm
        if abs(lag)>250 and change*lag>0:
            change=0
        candidate=self.bias+change
        raw=self.hover_rpm+self.velocity_gain*speed_error+candidate
        if not ((raw>6400 and change>0) or (raw<0 and change<0)):
            self.bias=clamp(candidate,-self.hover_rpm,6400-self.hover_rpm)
        self.command=round(clamp(self.hover_rpm+self.velocity_gain*speed_error+self.bias,0,6400))
        return self.command
