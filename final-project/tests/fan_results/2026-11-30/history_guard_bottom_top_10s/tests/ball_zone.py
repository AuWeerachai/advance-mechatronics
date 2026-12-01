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
GUARD_TIMEOUT_SECONDS = 1.5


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

    def update(self, time_s, adc, rpm, previous_command):
        self.history.append((time_s, adc, previous_command))
        while self.history and time_s - self.history[0][0] > HISTORY_SECONDS:
            self.history.popleft()
        if not self.active:
            peak_sample = max(self.history, key=lambda sample: sample[1])
            earlier = [sample[1] for sample in self.history if sample[0] < peak_sample[0]]
            rising_before_peak = earlier and peak_sample[1] - min(earlier) >= GUARD_PRIOR_RISE_ADC
            if (rising_before_peak and PEAK_MIN_ADC <= peak_sample[1] <= PEAK_MAX_ADC
                    and peak_sample[1] - adc >= GUARD_DROP_ADC and rpm >= GUARD_MIN_RPM):
                self.active = True
                self.started = time_s
                self.recovery_since = None
                self.peak = peak_sample[1]
                # Preserve the airflow actually present at entry. A command
                # stored at the peak may be a brief derivative braking pulse.
                self.command_limit = rpm
                self.events.append(dict(time_s=time_s, event='guard_dip', adc=adc,
                                        peak_adc=self.peak, limit_rpm=self.command_limit))
        if self.active:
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
