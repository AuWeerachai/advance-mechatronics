import unittest
from ball_motion import BallMotion, MotionController, HoverMoveController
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
        for i in range(1,25):s.tick(i*.1,2380,2)
        self.assertEqual(s.index,1)
        for i in range(25,41):s.tick(i*.1,1950,3)
        s.tick(4.1,2200,0);self.assertEqual(s.hold_time,0)
        for i in range(1,54):s.tick(4.1+i*.1,1950,3)
        self.assertEqual(s.index,2)
        now=s.last_time
        for i in range(1,54):s.tick(now+i*.1,2380,2)
        self.assertEqual(s.index,3)
        now=s.last_time
        for i in range(1,54):s.tick(now+i*.1,2915,1)
        self.assertEqual(s.phase,'done')
        self.assertEqual(len(s.results),4)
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
        for i in range(1,302):s.tick(i*.1,1900,3)
        self.assertEqual(s.phase,'target timeout')
        self.assertEqual(s.request,0)

    def test_airborne_punch_is_smaller_than_lift_from_rest(self):
        s=Sequence();s.start_target(0,0)
        self.assertEqual(s.pid.launch_rpm,5000)
        s.start_target(1,0)
        self.assertEqual(s.pid.launch_rpm,4735)
        s.start_target(2,0)
        self.assertEqual(s.pid.launch_rpm,4750)
        s.hover_command_rpm=4130
        s.start_target(1,0)
        self.assertEqual(s.pid.hover,4130)
        self.assertEqual(s.request,4130)
        self.assertEqual(s.pid.launch_rpm,4730)

    def test_measured_hover_is_carried_to_next_target(self):
        s=Sequence();s.start_target(0,0)
        for i in range(1,24):s.tick(i*.1,2380,2,4140,4140)
        self.assertEqual(s.index,1)
        self.assertEqual(s.hover_command_rpm,4140)
        self.assertEqual(s.pid.hover,4140)
        self.assertEqual(s.pid.launch_rpm,4740)

    def test_hover_capture_preserves_command_not_measured_rpm(self):
        s=Sequence();s.start_target(0,0)
        for i in range(1,24):s.tick(i*.1,2380,2,4260,4158)
        self.assertEqual(s.hover_command_rpm,4158)
        self.assertEqual(s.results[0]['measured_hover_rpm'],4260)
        self.assertEqual(s.results[0]['hover_command_rpm'],4158)

    def test_preparation_does_not_average_braking_into_hover(self):
        s=Sequence();s.start_target(0,0)
        for i in range(1,19):s.tick(i*.1,2380,2,4200,3908)
        for i in range(19,27):s.tick(i*.1,2380,2,4200,4158)
        self.assertEqual(s.index,0)
        for i in range(27,31):s.tick(i*.1,2380,2,4200,4158)
        self.assertEqual(s.index,1)
        self.assertEqual(s.hover_command_rpm,4158)

    def test_still_moving_does_not_start_next_punch(self):
        s=Sequence();s.start_target(1,0)
        for i in range(1,41):s.tick(i*.1,1950,3,4200)
        for i in range(41,55):s.tick(i*.1,1950+(i-40)*10,3,4200)
        self.assertGreaterEqual(s.hold_time,5)
        self.assertEqual(s.index,1)

    def test_descent_correction_is_cleared_on_target_entry(self):
        s=Sequence();s.start_target(0,0)
        s.tick(.1,2750,1)
        s.pid.integral=-400
        s.tick(.2,2380,2)
        self.assertGreater(s.pid.integral,-50)

    def test_descent_restores_hover_when_motion_begins(self):
        m=BallMotion();m.update(0,403)
        c=HoverMoveController(4150)
        self.assertEqual(c.update(m,565,.1),3850)
        m.distance=425;m.velocity=-100
        self.assertGreater(c.update(m,565,.1),4100)
        self.assertEqual(c.mode,'settle')

    def test_no_motion_increases_drive_then_stops_at_hardware_limit(self):
        m=BallMotion();m.update(0,565)
        c=HoverMoveController(4150)
        for i in range(31):result=c.update(m,403,.1)
        self.assertGreater(result,4750)
        self.assertLessEqual(result,6400)
        for i in range(250):result=c.update(m,403,.1)
        self.assertEqual(result,0)
        self.assertEqual(c.mode,'no response')

    def test_escalation_waits_for_actual_fan_speed(self):
        m=BallMotion();m.update(0,565)
        c=HoverMoveController(4150)
        for i in range(30):c.update(m,403,.1,False,4150)
        self.assertEqual(c.launch_rpm,4750)
        for i in range(12):c.update(m,403,.1,False,4750)
        self.assertEqual(c.launch_rpm,4850)

    def test_inside_band_still_corrects_toward_center(self):
        m=BallMotion();m.update(0,600)
        c=HoverMoveController(4150);c.mode='settle'
        self.assertGreater(c.update(m,565,.1,True),4150)
        m.distance=530
        self.assertLess(c.update(m,565,.1,True),4150)

    def test_arrival_hover_does_not_jump_during_fast_rise(self):
        m=BallMotion();m.update(0,300);m.velocity=100
        c=HoverMoveController(4150);c.mode='settle';c.arrival_hover=4310
        c.update(m,239,.1,True,4500)
        self.assertEqual(c.support_rpm,4150)
        m.velocity=0
        c.update(m,239,.1,True,4200)
        self.assertEqual(c.support_rpm,4155)

    def test_upper_limit_and_sampling_gap(self):
        s=Sequence();s.start_target(0,0)
        self.assertEqual(s.tick(.1,3201,1),0)
        self.assertEqual(s.phase,'position stop')
        s=Sequence();s.start_target(0,0)
        self.assertEqual(s.tick(1,1950,3),0)
        self.assertEqual(s.phase,'timing stop')


if __name__=='__main__':unittest.main()
