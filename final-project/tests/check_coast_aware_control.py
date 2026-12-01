import unittest
from coast_aware_control import PlantBounds,advance,coast_peak,CoastAwareGovernor


class CoastAwareChecks(unittest.TestCase):
    def test_zero_request_does_not_stop_rotor_instantly(self):
        p,v,r=advance(0,100,5000,0,.06,PlantBounds())
        self.assertGreater(r,4500)
        self.assertGreater(v,100)
        self.assertGreater(p,6)

    def test_hotter_fan_needs_more_stopping_distance(self):
        m=PlantBounds()
        slow=coast_peak(0,150,4200,0,.06,m)
        hot=coast_peak(0,150,5200,0,.06,m)
        self.assertGreater(hot,slow)

    def test_slower_coast_needs_earlier_reduction(self):
        fast=coast_peak(0,150,5000,0,.06,PlantBounds(coast_s=.5))
        slow=coast_peak(0,150,5000,0,.06,PlantBounds(coast_s=1.2))
        self.assertGreater(slow,fast)

    def test_reduces_drive_before_crossing_target(self):
        g=CoastAwareGovernor()
        command=g.limit(5500,200,120,300,5100,.06)
        self.assertLess(command,5500)
        self.assertTrue(g.coasting_required)

    def test_does_not_invent_negative_motor_command(self):
        g=CoastAwareGovernor()
        self.assertEqual(g.limit(6000,200,180,500,5500,.06),0)

    def test_falling_ball_can_receive_more_lift(self):
        g=CoastAwareGovernor()
        self.assertEqual(g.limit(5000,200,50,-200,4000,.06),5000)


if __name__=='__main__':unittest.main()
