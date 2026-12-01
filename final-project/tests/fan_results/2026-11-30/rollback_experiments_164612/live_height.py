"""Live settings for the hardware diagnostic; no firmware changes."""
import json
import math
from pathlib import Path


class LiveHeightSettings:
    def __init__(self, path):
        self.path = Path(path)
        self.last_text = None
        self.next_check = 0

    def apply(self, trial, sample):
        now = sample['time_s']
        if now < self.next_check:
            return
        self.next_check = now + 0.1
        text = self.path.read_text()
        if text == self.last_text:
            return
        values = json.loads(text)
        limits = {'kp': (0, 20), 'ki': (0, 5), 'kd': (0, 10),
                  'hover_rpm': (0, 6400), 'integral_limit': (0, 1500)}
        for name, (low, high) in limits.items():
            value = values[name]
            if not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError('Invalid live setting: ' + name)
        target = values['target']
        if target not in trial.target_settings:
            raise ValueError('Invalid live target')
        if 'integral_rpm' in values and not -values['integral_limit'] <= values['integral_rpm'] <= values['integral_limit']:
            raise ValueError('Invalid live integral')
        if target != trial.phase:
            if trial.phase == 'middle' and target == 'top':
                trial.dip_guard.leaveMiddle(now, sample['adc'], sample['rpm'])
            trial.targets = [target]
            trial.index = 0
            trial.phase = target
            trial.pid.resetIntegral()
            trial.hold_since = None
            trial.hold_time = 0
            trial.hold_samples = []
            trial.center_history = []
            trial.live_hold_reported = False
        # In live mode, automatic middle gain changes must not overwrite the operator.
        if target != 'bottom':
            trial.middle_flight_gains = None
            trial.catch_middle_adc = 0
        for name in ('kp', 'ki', 'kd', 'hover_rpm'):
            setattr(trial.pid, name, values[name])
        trial.default_integral_limit = values['integral_limit']
        trial.middle_integral_limit = values['integral_limit']
        trial.pid.integral = max(-values['integral_limit'], min(values['integral_limit'], trial.pid.integral))
        if 'integral_rpm' in values:
            trial.pid.integral = values['integral_rpm']
        self.last_text = text
        event = dict(event='live_settings', time_s=now, settings=values,
                     adc=sample['adc'], rpm=sample['rpm'])
        trial.events.append(event)
        print('LIVE SETTINGS', event, flush=True)
