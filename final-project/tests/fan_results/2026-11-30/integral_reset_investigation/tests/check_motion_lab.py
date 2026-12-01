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
        s=dict(time_s=0,adc=1900,distance_mm=584,velocity_mm_s=80,rpm=4300)
        p.begin_target(s)
        for i in range(1,151):
            s['time_s']=i*.02;p.update(s)
        self.assertGreater(p.hold_time,2.9)
        s.update(time_s=3.02,adc=1699);p.update(s)
        self.assertEqual(p.hold_time,0)
        s['adc']=1900
        for i in range(152,405):
            s['time_s']=i*.02;p.update(s)
            if p.index:break
        self.assertEqual(p.results[0]['target'],'bottom')
        self.assertGreaterEqual(p.results[0]['hold_seconds'],5)
        self.assertEqual(p.targets[p.index][0],'middle')

    def test_first_rise_enters_bottom_control(self):
        p=HoverSequence();p.phase='lift';p.command=4900
        s=dict(time_s=10,adc=1500,distance_mm=753,velocity_mm_s=150,rpm=4900)
        self.assertLess(p.update(s),p.settings['hover_command_rpm'])
        self.assertEqual(p.phase,'bottom')
        self.assertEqual([x[0] for x in p.targets],['bottom','middle','top'])

    def test_fan_measurement_terminates(self):
        p=FanSteps()
        self.assertEqual(p.update({'time_s':0}),0)
        self.assertEqual(p.update({'time_s':3}),3200)
        self.assertEqual(p.update({'time_s':23}),0)
        self.assertTrue(p.done)


if __name__=='__main__':unittest.main()
