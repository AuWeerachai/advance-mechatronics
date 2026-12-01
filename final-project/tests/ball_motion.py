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
        self.arrival_hover = hover
        self.support_rpm = float(hover)
        self.correction_limit = 250
        self.elapsed = 0.0
        self.settle_samples = deque()
        self.level_wait = 0.0
        self.down_rpm = hover-300
        self.events = []

    def update(self, motion, target, dt, inside=False, measured_rpm=None):
        error = motion.distance-target
        centered = abs(error)<=12
        self.elapsed += dt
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
            drive = self.launch_rpm if self.direction>0 else self.down_rpm
            if centered or (speed>=40 and travelled>=20) or self.direction*predicted_error<=0:
                self.mode = 'settle'
                self.events.append({'event':'motion_response','command_rpm':drive,'measured_rpm':measured_rpm,
                                    'distance_mm':motion.distance,'velocity_mm_s':motion.velocity,
                                    'acceleration_mm_s2':motion.acceleration,'move_duration_s':self.move_time})
                self.level_wait = 0.0
            else:
                # Wait for the fan to reach each step before judging its response.
                if measured_rpm is None or abs(measured_rpm-drive)<=150:
                    self.level_wait += dt
                else:
                    self.level_wait = 0.0
                if self.level_wait>=1:
                    new_drive = min(6400,drive+100) if self.direction>0 else max(3000,drive-100)
                    if new_drive==drive:
                        self.mode = 'no response'
                        return 0
                    if self.direction>0:
                        self.launch_rpm = new_drive
                    else:
                        self.down_rpm = new_drive
                    self.events.append({'event':'no_progress_increase','command_rpm':new_drive,
                                        'measured_rpm':measured_rpm,'distance_mm':motion.distance})
                    self.level_wait = 0.0
                    drive = new_drive
                return round(drive)
        if self.mode == 'no response':
            return 0
        if abs(motion.velocity)<60 and (measured_rpm is None or measured_rpm<=self.support_rpm+120):
            change = self.arrival_hover-self.support_rpm
            self.support_rpm += max(-50*dt, min(50*dt,change))
        position_correction = 0 if centered else .6*predicted_error
        if inside and not centered and abs(motion.velocity)<40:
            self.integral = max(-80, min(80,self.integral+.15*error*dt))
        velocity = 0 if abs(motion.velocity)<15 else motion.velocity
        request = self.support_rpm+position_correction+self.integral-.8*velocity-.04*acceleration
        # A new move is allowed only after motion has settled outside the band.
        self.settle_samples.append((self.elapsed, motion.distance))
        while len(self.settle_samples)>2 and self.elapsed-self.settle_samples[1][0]>=2:
            self.settle_samples.popleft()
        span = self.elapsed-self.settle_samples[0][0]
        average_speed = (self.settle_samples[0][1]-motion.distance)/span if span>0 else 0
        spread = max(x[1] for x in self.settle_samples)-min(x[1] for x in self.settle_samples)
        if not inside and span>=2 and abs(average_speed)<10 and spread<30:
            self.mode = 'move'
            new_direction = 1 if error>0 else -1
            if new_direction==self.direction and self.direction*(self.origin-motion.distance)<20:
                if new_direction>0:
                    self.launch_rpm = min(6400,self.launch_rpm+100)
                else:
                    self.down_rpm = max(3000,self.down_rpm-100)
            self.direction = new_direction
            self.origin = motion.distance
            self.move_time = self.quiet_time = self.level_wait = 0.0
            self.settle_samples.clear()
        return round(max(3500, min(4750, max(self.support_rpm-self.correction_limit,
                                           min(self.support_rpm+self.correction_limit, request)))))
