import unittest
from ball_motion import BallMotion, MotionController
from hold_bottom_top import Sequence


class MotionChecks(unittest.TestCase):
    def test_constant_upward_speed(self):
        m=BallMotion()
        for i in range(101):m.update(i*.05,800-40*i*.05)
        self.assertAlmostEqual(m.velocity,40,delta=.1)
        self.assertAlmostEqual(m.acceleration,0,delta=.1)

    def test_constant_acceleration(self):
        m=BallMotion()
        for i in range(101):
            t=i*.05;m.update(t,1000-.5*20*t*t)
        self.assertAlmostEqual(m.acceleration,20,delta=.5)
        self.assertTrue(85<m.velocity<100)

    def test_motion_reduces_drive_before_position_changes(self):
        m=BallMotion();m.update(0,600)
        c=MotionController(4250)
        stationary=c.update(m,565,.1)
        m.velocity=100
        rising=c.update(m,565,.1)
        m.acceleration=500
        accelerating=c.update(m,565,.1)
        self.assertGreater(stationary,rising)
        self.assertGreater(rising,accelerating)
        m.distance=900;m.velocity=m.acceleration=0
        self.assertLessEqual(c.update(m,565,.1),4700)
        self.assertEqual(MotionController(4250).update(m,565,.1),5150)

    def test_hold_reset_and_order(self):
        s=Sequence();s.start_target(0,0)
        for i in range(1,41):s.tick(i*.1,1950,3)
        self.assertEqual(s.index,0)
        s.tick(4.1,2200,0);self.assertEqual(s.hold_time,0)
        for i in range(1,54):s.tick(4.1+i*.1,1950,3)
        self.assertEqual(s.index,1)
        now=s.last_time
        for i in range(1,54):s.tick(now+i*.1,2915,1)
        self.assertEqual(s.phase,'done')
        self.assertEqual(len(s.results),2)
        self.assertEqual(s.request,0)

    def test_wrong_height_does_not_freeze_at_old_integral_limit(self):
        m=BallMotion();m.update(0,448)
        c=MotionController(4250);c.boosting=False
        first=c.update(m,565,.1)
        for i in range(150):last=c.update(m,565,.1)
        self.assertLess(c.integral,-250)
        self.assertLess(last,first-500)
        self.assertGreaterEqual(last,c.minimum)

    def test_target_timeout_stops_drive(self):
        s=Sequence();s.start_target(0,0)
        for i in range(1,302):s.tick(i*.1,2280,2)
        self.assertEqual(s.phase,'target timeout')
        self.assertEqual(s.request,0)

    def test_upper_limit_and_sampling_gap(self):
        s=Sequence();s.start_target(0,0)
        self.assertEqual(s.tick(.1,3201,1),0)
        self.assertEqual(s.phase,'position stop')
        s=Sequence();s.start_target(0,0)
        self.assertEqual(s.tick(1,1950,3),0)
        self.assertEqual(s.phase,'timing stop')


if __name__=='__main__':unittest.main()
