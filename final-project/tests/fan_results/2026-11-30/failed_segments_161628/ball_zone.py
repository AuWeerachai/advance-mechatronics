"""Experimental upward-sweep pattern detector; never controls the fan.

Begin a manual sweep below the middle LED. A matching ADC pattern is evidence
of the known dip, not proof of physical position. Reversals can look similar.
"""
from collections import deque


# Starting values from the recorded upward sweep, not a distance calibration.
LOWER_ADC = 2100
PEAK_MIN_ADC = 2350
PEAK_MAX_ADC = 2500
DIP_DROP_ADC = 70
DIP_FLOOR_ADC = 2050
UPPER_ADC = 2550
NEAR_LIMIT_ADC = 3100
HISTORY_SECONDS = 0.6
CONFIRM_SECONDS = 0.03
RECOVERY_SECONDS = 2.0
MAX_SAMPLE_GAP_SECONDS = 0.2

# Control experiment: detect earlier than the display-only classifier.
GUARD_DROP_ADC = 40
GUARD_PRIOR_RISE_ADC = 80
GUARD_MIN_RPM = 4000
GUARD_TIMEOUT_SECONDS = 5.0
MIDDLE_RECOVERY_TIMEOUT_SECONDS = 10.0
MIDDLE_REACQUIRE_ADC = 2050
MIDDLE_RETURN_TARGET_ADC = 2000
MIDDLE_DIP_DROP_ADC = 100
MIDDLE_DIP_ENTER_ADC = 2250
MIDDLE_RECOVERY_RPM_REDUCTION_PER_SECOND = 50
MIDDLE_RECOVERY_MAX_RPM_REDUCTION = 200
MIDDLE_REAPPROACH_MM_PER_SECOND = 60


class UpwardDipGuard:
    """Bound an ambiguous upward reading; do not invent a corrected height."""
    def __init__(self):
        self.history = deque()
        self.active = False
        self.started = None
        self.recovery_since = None
        self.peak = 0
        self.command_limit = 0
        self.failure = None
        self.events = []
        self.middle_departure_adc = None
        self.middle_departure_rpm = 0
        self.early_middle_brake = False
        self.middle_braking = False
        self.middle_peak_adc = 0
        self.middle_peak_rpm = 0

    def leaveMiddle(self, time_s, adc, rpm):
        # A completed centered middle hold supplies the prior position. The
        # first movement toward top can be an ADC drop, without a fresh rise.
        self.middle_departure_adc = adc
        self.middle_departure_rpm = rpm
        self.events.append(dict(time_s=time_s, event='leaving_centered_middle',
                                adc=adc, rpm=rpm))

    def update(self, time_s, adc, rpm, previous_command, target='top'):
        self.history.append((time_s, adc, previous_command))
        # Keep the approach through a short middle plateau. The sensor dip
        # can begin after the preceding rise has left a 0.6-second window.
        history_seconds = 2.0 if target == 'middle' and self.early_middle_brake else HISTORY_SECONDS
        while self.history and time_s - self.history[0][0] > history_seconds:
            self.history.popleft()
        recent=[sample for sample in self.history if time_s-sample[0]<=0.2]
        mean_adc=sum(sample[1] for sample in recent)/len(recent)
        if target=='middle' and not self.active:
            if adc<=MIDDLE_REACQUIRE_ADC:
                self.middle_peak_adc=0
                self.middle_peak_rpm=0
            elif 2350<=mean_adc<=2500 and mean_adc>self.middle_peak_adc:
                self.middle_peak_adc=mean_adc
                self.middle_peak_rpm=rpm
        if not self.active:
            peak_sample = max(self.history, key=lambda sample: sample[1])
            earlier = [sample[1] for sample in self.history if sample[0] < peak_sample[0]]
            rising_before_peak = earlier and peak_sample[1] - min(earlier) >= GUARD_PRIOR_RISE_ADC
            peak_adc = peak_sample[1]
            leaving_middle = (self.middle_departure_adc is not None
                              and rpm >= self.middle_departure_rpm + 100)
            if self.middle_departure_adc is not None:
                peak_adc = max(peak_adc, self.middle_departure_adc)
            suspected_dip = ((rising_before_peak or leaving_middle)
                             and PEAK_MIN_ADC <= peak_adc <= PEAK_MAX_ADC
                             and peak_adc - adc >= GUARD_DROP_ADC and rpm >= GUARD_MIN_RPM)
            if target == 'middle' and self.early_middle_brake:
                suspected_dip=(PEAK_MIN_ADC<=peak_adc<=PEAK_MAX_ADC
                               and peak_adc-adc>=60)
                if (self.middle_peak_adc>=2350 and self.middle_peak_adc-mean_adc>=60
                        and rpm>=self.middle_peak_rpm+100):
                    suspected_dip=True
                    peak_adc=max(peak_adc,self.middle_peak_adc)
            if target == 'middle' and not self.early_middle_brake:
                suspected_dip=(suspected_dip and peak_adc-adc>=MIDDLE_DIP_DROP_ADC
                               and adc<=MIDDLE_DIP_ENTER_ADC)
            above_middle = target == 'middle' and adc >= UPPER_ADC
            if suspected_dip or above_middle:
                self.active = True
                self.started = time_s
                self.recovery_since = None
                self.peak = peak_adc
                # Preserve the airflow actually present at entry. A command
                # stored at the peak may be a brief derivative braking pulse.
                self.command_limit = max(rpm, previous_command) if target == 'top' else rpm
                self.middle_braking = target == 'middle' and self.early_middle_brake and not above_middle
                self.events.append(dict(time_s=time_s, event='middle_brake' if self.middle_braking else 'guard_dip', adc=adc,
                                        peak_adc=self.peak, limit_rpm=self.command_limit,
                                        target=target, reason='above_middle' if above_middle else 'dip'))
                self.middle_departure_adc = None
        if self.active:
            if target == 'middle':
                if adc<=MIDDLE_REACQUIRE_ADC:
                    self.active=False
                    self.middle_braking=False
                    self.middle_peak_adc=0
                    self.middle_peak_rpm=0
                    self.history.clear()
                    self.events.append(dict(time_s=time_s,event='middle_lower_reference',adc=adc))
                    return adc
                if self.middle_braking:
                    # Keep lift from increasing while the apparent downward
                    # motion may be the known upward sensor dip.
                    recent=[row for row in self.history if time_s-row[0]<=0.22]
                    span=recent[-1][0]-recent[0][0]
                    values=[row[1] for row in recent]
                    mean_adc=sum(values)/len(values)
                    half=max(1,len(values)//2)
                    trend=sum(values[half:])/len(values[half:])-sum(values[:half])/half
                    back_at_peak=(span>=0.2 and time_s-self.started>=0.25
                                  and abs(mean_adc-self.peak)<=25 and trend>=-5
                                  and max(values)-min(values)<=120)
                    if back_at_peak:
                        if self.recovery_since is None:self.recovery_since=time_s
                        if time_s-self.recovery_since>=0.1:
                            self.active=False
                            self.middle_braking=False
                            self.history.clear()
                            self.history.append((time_s,adc,previous_command))
                            self.events.append(dict(time_s=time_s,event='middle_brake_released',adc=adc))
                            return adc
                    else:self.recovery_since=None
                    if adc>=UPPER_ADC or time_s-self.started>3.0:
                        self.middle_braking=False
                        self.started=time_s
                        self.recovery_since=None
                        self.events.append(dict(time_s=time_s,event='guard_dip',adc=adc,
                                                target=target,reason='middle_brake_not_settled'))
                    else:
                        return max(adc,self.peak)
                # Do not score a folded reading as middle. Return below the
                # ambiguous region before attempting a new upward approach.
                if time_s - self.started > MIDDLE_RECOVERY_TIMEOUT_SECONDS:
                    self.failure = 'middle recovery did not reach the lower reference'
                if adc <= MIDDLE_REACQUIRE_ADC:
                    if self.recovery_since is None:
                        self.recovery_since = time_s
                    if time_s - self.recovery_since >= 2 * CONFIRM_SECONDS:
                        self.active = False
                        self.history.clear()
                        self.events.append(dict(time_s=time_s,event='middle_lower_reference',adc=adc))
                        return adc
                else:
                    self.recovery_since = None
                return max(adc, self.peak)
            if time_s - self.started > GUARD_TIMEOUT_SECONDS or adc < DIP_FLOOR_ADC:
                self.failure = 'ambiguous sensor crossing did not recover'
            if adc >= UPPER_ADC:
                if self.recovery_since is None:
                    self.recovery_since = time_s
                if time_s - self.recovery_since >= CONFIRM_SECONDS:
                    self.active = False
                    self.history.clear()
                    self.events.append(dict(time_s=time_s, event='guard_recovered', adc=adc))
            else:
                self.recovery_since = None
            return max(adc, self.peak)
        if adc >= UPPER_ADC:
            self.middle_departure_adc = None
        return adc


class BallZone:
    def __init__(self):
        self.history = deque()
        self.zone = 'unknown'
        self.lower_seen = False
        self.upper_seen = False
        self.near_limit_seen = False
        self.last_time = None
        self.drop_since = None
        self.dip_started = None
        self.recovery_since = None
        self.peak = 0
        self.trough = 4095
        self.events = []

    def update(self, time_s, adc):
        if self.last_time is not None:
            if time_s <= self.last_time or time_s - self.last_time > MAX_SAMPLE_GAP_SECONDS:
                self.__init__()
        self.last_time = time_s
        self.history.append((time_s, adc))
        while self.history and time_s - self.history[0][0] > HISTORY_SECONDS:
            self.history.popleft()

        # After the near-range boundary, low ADC may be the folded response.
        # Require a new manual sweep instead of silently calling it bottom.
        if adc >= NEAR_LIMIT_ADC:
            self.near_limit_seen = True
        if self.near_limit_seen:
            self.zone = 'near_range_unknown'
            return self.zone

        if self.dip_started is not None:
            self.trough = min(self.trough, adc)
            if time_s - self.dip_started > RECOVERY_SECONDS or adc < DIP_FLOOR_ADC:
                self.zone = 'ambiguous'
                self.dip_started = None
                self.lower_seen = False
                self.history.clear()
            elif adc >= UPPER_ADC:
                if self.recovery_since is None:
                    self.recovery_since = time_s
                if time_s - self.recovery_since >= CONFIRM_SECONDS:
                    self.events.append(dict(time_s=time_s, event='dip_pattern_seen',
                                            peak_adc=self.peak, trough_adc=self.trough))
                    self.dip_started = None
                    self.upper_seen = True
                    self.zone = 'upper_candidate'
            else:
                self.recovery_since = None
            return self.zone

        if self.upper_seen:
            self.zone = 'upper_candidate' if adc >= UPPER_ADC else 'descending_ambiguous'
            return self.zone

        if adc <= LOWER_ADC:
            self.lower_seen = True
            self.zone = 'lower_adc'
        elif self.lower_seen:
            self.zone = 'middle_candidate'
        else:
            self.zone = 'unknown'

        peak = max(value for _, value in self.history)
        if self.lower_seen and PEAK_MIN_ADC <= peak <= PEAK_MAX_ADC and peak - adc >= DIP_DROP_ADC:
            if self.drop_since is None:
                self.drop_since = time_s
            if time_s - self.drop_since >= CONFIRM_SECONDS:
                self.peak = peak
                self.trough = adc
                self.dip_started = time_s
                self.recovery_since = None
                self.zone = 'dip_suspected'
                self.events.append(dict(time_s=time_s, event=self.zone, peak_adc=peak, adc=adc))
        else:
            self.drop_since = None

        if adc >= UPPER_ADC:
            self.upper_seen = True
            self.zone = 'upper_candidate'
        return self.zone
