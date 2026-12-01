"""Assumed plant stress test, not a validation of real ball mechanics."""
import random
from feedback_hover import MotionEstimate, HeightFeedback


def simulate(gains, seed=1, force_gain=2, drag=2, fan_tau=.5, coast_aware=False):
    random.seed(seed)
    dt=.02;rpm=0.;position=0.;velocity=0.;command=0
    estimator=MotionEstimate();controller=HeightFeedback(**gains)
    if coast_aware:
        from coast_aware_control import CoastAwareGovernor
        governor=CoastAwareGovernor()
    targets=[200.,350.,500.];index=0;hold=0;maximum=0;rows=[]
    for i in range(5000):
        t=i*dt
        rpm+=(command-rpm)*dt/(fan_tau if command>=rpm else fan_tau*1.3)
        hover=4158+.1*position
        acceleration=force_gain*(rpm-hover)-drag*velocity
        # The measured need for more drive to lift off is represented only in
        # this assumed plant, not as a launch command in the controller.
        if position<=0 and rpm<4800:
            velocity=0;position=0
        else:
            velocity+=acceleration*dt
            position=max(0,position+velocity*dt)
        noise=random.gauss(0,6)
        if random.random()<.01:noise+=random.choice([-35,35])
        estimator.update(position+noise,dt)
        if i%3==0:
            previous_bias=controller.bias
            command=controller.update(targets[index],estimator.position,estimator.velocity,rpm,.06)
            if coast_aware:
                limited=governor.limit(command,targets[index],estimator.position,estimator.velocity,rpm,.06)
                if limited<command and controller.bias>previous_bias:controller.bias=previous_bias
                controller.command=command=limited
        hold=hold+dt if abs(position-targets[index])<=30 else 0
        rows.append((t,position,velocity,rpm,command,targets[index]))
        maximum=max(maximum,position)
        if position>650:return False,t,maximum,rows
        if hold>=5:
            index+=1;hold=0
            if index==len(targets):return True,t,maximum,rows
    return False,t,maximum,rows


if __name__=='__main__':
    results=[]
    for kp in [.4,.8,1.2,2,3,4]:
        for ki in [.2,.5,1,2,4]:
            for pos in [.3,.6,1.0]:
                gains=dict(position_gain=pos,velocity_gain=kp,integral_gain=ki,maximum_speed=150)
                trials=[simulate(gains,seed=k,force_gain=g,drag=d,fan_tau=t)[:3]
                        for k,g,d,t in [(1,1,2,.5),(2,2,2,.5),(3,4,3,.7)]]
                score=sum(x[0] for x in trials)
                results.append((score,sum(x[1] for x in trials),gains,trials))
    for r in sorted(results,key=lambda x:(-x[0],x[1]))[:8]:print(r)
