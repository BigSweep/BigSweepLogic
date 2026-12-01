"""Encoder travel controller matching the physical driver's sign conventions."""
import math

METERS_PER_COUNT=2*math.pi*.112/(64*576)
WHEEL_BASE=.57


def wheel_travel(raw,baseline):
    # Physical driver: M1=right (encoder inverted), M2=left; linear odom sign=-1.
    return (-(raw[1]-baseline[1])*METERS_PER_COUNT,
             (raw[0]-baseline[0])*METERS_PER_COUNT)


def command(left,right,previous_speed,dt,target=1.,max_speed=.08,min_speed=.025,acceleration=.04):
    remaining=target-(left+right)/2
    if remaining<=0:return 0.,0.
    desired=min(max_speed,max(min_speed,.6*remaining))
    speed=min(desired,previous_speed+acceleration*min(dt,.1))
    # Positive angular command reduces left-forward travel relative to right
    # for the current driver's linear sign and motor/encoder inversion mapping.
    limit=min(.12,1.4*speed/WHEEL_BASE)
    angular=max(-limit,min(limit,2.5*(left-right)))
    return speed,angular


def adaptive_command(left,right,left_velocity,right_velocity,raw_base,dt,target=1.):
    """Ramp native command within 1000 while regulating measured ground speed.

    The nominal driver m/s conversion is retained; raw_base/1000 is its input.
    Never infer actual speed from raw_base. Caller enforces freshness/overspeed.
    """
    remaining=target-(left+right)/2
    if remaining<=0:return 0.,0.,raw_base,0.
    desired=min(.08,max(.04,.4*remaining))
    error=desired-(left_velocity+right_velocity)/2
    change=max(-2000*dt,min(200*dt,6000*error*dt))
    raw_base=max(0.,min(1000.,raw_base+change))
    correction=4000*(left-right)+400*(left_velocity-right_velocity)
    correction=max(-min(100.,.4*raw_base),min(min(100.,.4*raw_base),correction))
    return raw_base/1000.,2*correction/(1000*WHEEL_BASE),raw_base,desired
