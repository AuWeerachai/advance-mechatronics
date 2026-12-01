"""Predictive upward-motion constraint for a fan with no active braking.

Host model evaluation only. The fan step times are measured; ball force bounds
and full coast-down behavior still need validation against hardware data.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PlantBounds:
    spin_up_s: float = .54
    coast_s: float = .74
    hover_rpm: float = 4100
    acceleration_per_rpm: float = 2.0
    velocity_drag: float = 0.0


def advance(position, velocity, rpm, request, dt, model):
    # Lower electrical drive causes passive coast-down, never an RPM jump.
    tau=model.spin_up_s if request>=rpm else model.coast_s
    next_rpm=request+(rpm-request)*math.exp(-dt/tau)
    mean_rpm=.5*(rpm+next_rpm)
    acceleration=model.acceleration_per_rpm*(mean_rpm-model.hover_rpm)-model.velocity_drag*velocity
    # With airflow removed, the model never invents downward actuation.
    # Omitting additional downward drag makes this an upward-stop estimate.
    acceleration=max(-9810.0,acceleration)
    next_velocity=velocity+acceleration*dt
    next_position=position+velocity*dt+.5*acceleration*dt*dt
    return next_position,next_velocity,next_rpm


def coast_peak(position, velocity, rpm, request, control_interval, model):
    """Apply one control interval, then remove drive and predict highest position."""
    peak=position
    dt=.01
    time=0.0
    for i in range(600):
        command=request if time<control_interval else 0.0
        position,velocity,rpm=advance(position,velocity,rpm,command,dt,model)
        peak=max(peak,position)
        time+=dt
        if time>=control_interval and velocity<=0 and rpm<model.hover_rpm:
            return peak
    return float('inf')


class CoastAwareGovernor:
    def __init__(self,models=None,margin_mm=25):
        self.models=models or [PlantBounds(acceleration_per_rpm=g,coast_s=t)
                               for g in (1.0,2.0,4.0) for t in (.74,1.2)]
        self.margin_mm=margin_mm
        self.predicted_peak=None
        self.coasting_required=False

    def peak(self,position,velocity,rpm,request,dt):
        return max(coast_peak(position,velocity,rpm,request,dt,m) for m in self.models)

    def limit(self,request,target,position,velocity,rpm,dt):
        upper=target+self.margin_mm
        self.predicted_peak=self.peak(position,velocity,rpm,request,dt)
        self.coasting_required=False
        if self.predicted_peak<=upper:
            return request
        minimum_peak=self.peak(position,velocity,rpm,0,dt)
        if minimum_peak>upper:
            self.coasting_required=True
            self.predicted_peak=minimum_peak
            return 0
        low=0;high=request
        for i in range(12):
            middle=(low+high)/2
            if self.peak(position,velocity,rpm,middle,dt)<=upper:low=middle
            else:high=middle
        self.predicted_peak=self.peak(position,velocity,rpm,low,dt)
        return int(low)
