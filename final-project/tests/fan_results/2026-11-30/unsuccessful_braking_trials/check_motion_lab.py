import unittest
from motion_lab import Motion, FanSteps, VelocityControl, HoverSequence


class MotionLabChecks(unittest.TestCase):
    def model(self):
        return dict(delay_s=.2,max_velocity_mm_s=100,position_gain=.8,
                    hover_command_rpm=4150,velocity_kp=2,velocity_ki=1)

    def test_motion_estimates(self):
        m=Motion()
        for i in range(201):
            t=i*.02;m.update(t,600-20*t-.5*10*t*t)
        self.assertAlmostEqual(m.acceleration,10,delta=.1)
        self.assertAlmostEqual(m.velocity,58.8,delta=.1)

    def test_stalled_ball_causes_increasing_drive(self):
        c=VelocityControl(self.model(),403)
        first=c.update(565,0,.02)
        for i in range(100):last=c.update(565,0,.02)
        self.assertGreater(last,first+150)
        self.assertLessEqual(last,6400)

    def test_brakes_before_arrival_in_both_directions(self):
        c=VelocityControl(self.model(),403)
        still=c.update(450,0,.02)
        fast=c.update(450,300,.02)
        self.assertLess(fast,still)
        c=VelocityControl(self.model(),565)
        still=c.update(500,0,.02)
        falling=c.update(500,-300,.02)
        self.assertGreater(falling,still)

    def test_saturation_recovers(self):
        c=VelocityControl(self.model(),239)
        for i in range(10000):c.update(800,0,.02)
        self.assertLessEqual(c.update(800,0,.02),6400)
        self.assertLess(c.update(239,500,.02),6400)

    def test_sequence_counts_adc_band_and_resets_outside(self):
        p=HoverSequence()
        s=dict(time_s=0,adc=2700,distance_mm=305,velocity_mm_s=80,rpm=4300)
        p.begin_target(s)
        for i in range(1,151):
            s['time_s']=i*.02;p.update(s)
        self.assertGreater(p.hold_time,2.9)
        s.update(time_s=3.02,adc=2499);p.update(s)
        self.assertEqual(p.hold_time,0)
        s['adc']=2700
        for i in range(152,405):
            s['time_s']=i*.02;p.update(s)
            if p.index:break
        self.assertEqual(p.results[0]['target'],'top')
        self.assertGreaterEqual(p.results[0]['hold_seconds'],5)
        self.assertEqual(p.targets[p.index][0],'bottom')

    def test_descent_restores_lift_before_target(self):
        p=HoverSequence();p.index=1;p.command=3650
        sample=dict(time_s=0,adc=2350,distance_mm=413,velocity_mm_s=-100,rpm=3650)
        p.begin_target(sample);p.controller.integral=-500
        for i in range(1,31):
            sample.update(time_s=i*.02,distance_mm=413+110*i*.02,adc=2300)
            p.update(sample)
        self.assertTrue(any(e.get('action')=='brake_descent' for e in p.events))
        self.assertGreater(p.command,4158)
        self.assertLess(sample['distance_mm'],565)
        self.assertEqual(p.controller.integral,0)

    def test_fan_measurement_terminates(self):
        p=FanSteps()
        self.assertEqual(p.update({'time_s':0}),0)
        self.assertEqual(p.update({'time_s':3}),3200)
        self.assertEqual(p.update({'time_s':23}),0)
        self.assertTrue(p.done)


if __name__=='__main__':unittest.main()
