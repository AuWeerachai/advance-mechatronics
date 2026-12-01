"""One bounded airflow reduction from a verified hover, then restore and stop."""
from hold_bottom_top import Sequence, run, CUTOFF_ADC
from tune_ball_hover import ball_distance


class HoverProbe(Sequence):
    def __init__(self):
        super().__init__()
        self.probe_stage = 'acquire'

    def tick(self, now, adc, band, measured_rpm=4250, command_rpm=None):
        if self.probe_stage == 'acquire':
            request = super().tick(now, adc, band, measured_rpm, command_rpm)
            if self.results:
                self.probe_stage = 'baseline'
                self.probe_started = now
                self.probe_adc = adc
                self.index = 0
                self.request = self.hover_command_rpm
                print('HOVER CAPTURED: %d RPM, ADC %d. Hold baseline before reduction.'%(self.hover_command_rpm,adc),flush=True)
            return self.request
        dt = now-self.last_time
        self.last_time = now
        if dt<0 or dt>.5 or adc>CUTOFF_ADC or adc<500:
            self.phase = 'probe limit stop'
            self.request = 0
            return 0
        if dt>0:
            self.motion.update(now, ball_distance(adc,self.calibration))
        if self.probe_stage == 'baseline':
            if now-self.probe_started>=2:
                self.probe_stage = 'reduction'
                self.probe_started = now
                self.probe_adc = adc
                self.request = self.hover_command_rpm-150
                print('REDUCE: %d RPM; ADC starts at %d.'%(self.request,adc),flush=True)
        elif self.probe_stage == 'reduction':
            if abs(adc-self.probe_adc)>=100 or now-self.probe_started>=2:
                self.results.append({'probe':'reduction','start_adc':self.probe_adc,'end_adc':adc,
                                     'duration_s':now-self.probe_started,'rpm_drop':150})
                self.probe_stage = 'restore'
                self.probe_started = now
                self.request = self.hover_command_rpm
                print('RESTORE hover %d RPM at ADC %d.'%(self.request,adc),flush=True)
        elif self.probe_stage == 'restore' and now-self.probe_started>=4:
            self.results.append({'probe':'restore','end_adc':adc,'measured_rpm':measured_rpm})
            self.phase = 'done'
            self.request = 0
        return self.request


if __name__ == '__main__':
    run(HoverProbe(), 'hover_probe')
