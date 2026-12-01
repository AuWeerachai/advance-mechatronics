import unittest
from motion_lab import Motion, FanSteps, VelocityControl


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

    def test_fan_measurement_terminates(self):
        p=FanSteps()
        self.assertEqual(p.update({'time_s':0}),0)
        self.assertEqual(p.update({'time_s':3}),3200)
        self.assertEqual(p.update({'time_s':23}),0)
        self.assertTrue(p.done)


if __name__=='__main__':unittest.main()
