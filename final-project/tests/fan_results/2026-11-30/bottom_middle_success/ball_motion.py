"""Filtered motion estimates for the host bench controller. Upward is positive."""
from collections import deque


class BallMotion:
    def __init__(self):
        self.samples = deque()
        self.distance = None
        self.velocity = 0.0
        self.acceleration = 0.0
        self.previous_time = None

    def update(self, now, distance):
        if self.previous_time is None:
            self.distance = distance
            self.previous_time = now
            self.samples.append((now, distance))
            return
        dt = now-self.previous_time
        if not 0 < dt <= 0.5:
            raise ValueError('Invalid motion sample interval')
        self.previous_time = now
        # Position is already ADC-filtered in firmware; smooth residual jitter.
        self.distance += dt/(0.02+dt)*(distance-self.distance)
        self.samples.append((now, self.distance))
        while len(self.samples)>2 and now-self.samples[1][0]>=0.20:
            self.samples.popleft()
        oldest_time, oldest_distance = self.samples[0]
        boundary = now-0.20
        if oldest_time < boundary and len(self.samples)>1:
            next_time, next_distance = self.samples[1]
            fraction = (boundary-oldest_time)/(next_time-oldest_time)
            oldest_distance += fraction*(next_distance-oldest_distance)
            oldest_time = boundary
        velocity = (oldest_distance-self.distance)/(now-oldest_time)
        previous_velocity = self.velocity
        self.velocity += dt/(0.08+dt)*(velocity-self.velocity)
        acceleration = (self.velocity-previous_velocity)/dt
        self.acceleration += dt/(0.15+dt)*(acceleration-self.acceleration)


class MotionController:
    def __init__(self, hover):
        self.hover = hover
        self.integral = 0.0
        self.p = self.d = self.a = 0.0
        self.minimum = 3600
        self.maximum = 4700
        self.launch_rpm = 5150
        self.boosting = True

    def update(self, motion, target, dt):
        error = motion.distance-target
        self.p = 1.0*error
        self.d = -0.8*motion.velocity
        self.a = -0.08*motion.acceleration
        # End the launch using measured motion, not a preset pulse length.
        predicted_error = error-motion.velocity*0.5-0.5*motion.acceleration*0.5**2
        if self.boosting and (motion.velocity >= 120 or predicted_error <= 40):
            self.boosting = False
        if self.boosting and error > 120 and predicted_error > 40:
            return self.launch_rpm
        candidate = self.integral
        if not self.boosting and abs(motion.velocity)<50:
            # A persistent wrong height must keep correcting the airflow.
            # Bound this correction by the available drive, not +/-250 RPM.
            candidate = max(self.minimum-self.hover,
                            min(self.maximum-self.hover, candidate+0.35*error*dt))
        output = self.hover+self.p+self.d+self.a+candidate
        if not ((output>self.maximum and error>0) or (output<self.minimum and error<0)):
            self.integral=candidate
        output=self.hover+self.p+self.d+self.a+self.integral
        # While well above target, do not request more than supporting airflow.
        if error < -60:
            output = min(output, self.hover)
        return round(max(self.minimum, min(self.maximum, output)))


class AcquireHoverController(MotionController):
    """Lift once, then hold the observed supporting speed to measure equilibrium."""
    def __init__(self, hover):
        super().__init__(hover)
        self.launch_rpm = 5000
        self.slowing = True

    def update(self, motion, target, dt, measured_rpm=None):
        if self.boosting:
            request = super().update(motion, target, dt)
            if self.boosting:
                return request
        if self.slowing and measured_rpm is not None:
            if measured_rpm>self.hover+120:
                return round(self.hover-250)
            self.slowing = False
        return round(self.hover)


class HoverMoveController:
    """Move from an observed hover, then return to its supporting airflow."""
    def __init__(self, hover):
        self.hover = hover
        self.integral = 0.0
        self.launch_rpm = min(4750, hover+600)
        self.mode = 'move'
        self.direction = None
        self.origin = None
        self.quiet_time = 0.0
        self.move_time = 0.0

    def update(self, motion, target, dt, inside=False):
        error = motion.distance-target
        if self.direction is None:
            self.direction = 1 if error>0 else -1
            self.origin = motion.distance
        travelled = self.direction*(self.origin-motion.distance)
        speed = self.direction*motion.velocity
        # Account for the fan response lag; acceleration is bounded because
        # differentiating the Sharp reading amplifies small fluctuations.
        acceleration = max(-200, min(200, motion.acceleration))
        predicted_error = error-motion.velocity*.5-.5*acceleration*.5**2
        if self.mode == 'move':
            self.move_time += dt
            if inside or (speed>=40 and travelled>=10) or self.direction*predicted_error<=0:
                self.mode = 'settle'
            elif self.move_time>3:
                self.mode = 'no response'
                return 0
            else:
                return round(self.launch_rpm if self.direction>0 else self.hover-220)
        if self.mode == 'no response':
            return 0
        position_correction = 0 if inside else .6*predicted_error
        velocity = 0 if abs(motion.velocity)<15 else motion.velocity
        request = self.hover+position_correction-.8*velocity-.04*acceleration
        # A new move is allowed only after motion has settled outside the band.
        if not inside and abs(motion.velocity)<20 and abs(acceleration)<80:
            self.quiet_time += dt
        else:
            self.quiet_time = 0.0
        if self.quiet_time>=2:
            self.mode = 'move'
            self.direction = 1 if error>0 else -1
            self.origin = motion.distance
            self.move_time = self.quiet_time = 0.0
        return round(max(3500, min(4750, max(self.hover-250, min(self.hover+250, request)))))
