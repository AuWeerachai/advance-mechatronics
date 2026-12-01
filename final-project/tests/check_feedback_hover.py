import unittest
from feedback_hover import HeightFeedback, MotionEstimate
from simulate_feedback_hover import simulate


class FeedbackChecks(unittest.TestCase):
    def controller(self):
        return HeightFeedback(position_gain=1,velocity_gain=2,integral_gain=1)

    def test_no_movement_keeps_increasing_drive(self):
        c=self.controller();rpm=4158
        outputs=[]
        for i in range(70):
            rpm=c.update(200,0,0,rpm,.1);outputs.append(rpm)
        self.assertGreater(outputs[-1],5000)
        self.assertGreater(outputs[-1],outputs[0])

    def test_actual_fan_lag_blocks_extra_integral(self):
        c=self.controller();c.command=5000;c.bias=500
        c.update(200,0,0,4000,.1)
        self.assertEqual(c.bias,500)

    def test_motion_brakes_before_arrival(self):
        rising=self.controller();still=self.controller()
        self.assertLess(rising.update(200,170,180,4158,.1),
                        still.update(200,170,0,4158,.1))
        falling=self.controller()
        self.assertGreater(falling.update(200,230,-180,4158,.1),4158)

    def test_single_bad_sample_is_rejected(self):
        e=MotionEstimate()
        for i in range(30):e.update(200,.02)
        e.update(300,.02)
        self.assertAlmostEqual(e.position,200)
        self.assertAlmostEqual(e.velocity,0)

    def test_assumed_plants_complete_three_holds(self):
        gains=dict(position_gain=1,velocity_gain=2,integral_gain=1,maximum_speed=150)
        for seed,gain,drag,tau in [(1,1,2,.5),(2,2,2,.5),(3,4,3,.7)]:
            ok,elapsed,maximum,rows=simulate(gains,seed,gain,drag,tau)
            self.assertTrue(ok)
            self.assertLess(maximum,650)


if __name__=='__main__':unittest.main()
