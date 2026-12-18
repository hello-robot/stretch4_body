import math


def get_safe_velocity_cap(v_des, d, accel, delay_s, v_min):
    """
    Return v_des, capped at the speed the joint can still stop from in the distance d it has left before its limit,
    in the direction of v_des. The cap counts the delay before a new speed takes effect, then braking at accel:
        v * delay_s + v^2 / (2 * accel) = d
    So the joint slows down smoothly as it gets close to the limit. Returns 0 once the cap is down to v_min,
    or when there is no distance left.

    Use one set of units, eg. rad, rad/s and rad/s^2, or m, m/s and m/s^2.
    v_des: requested velocity, signed
    d: distance left to where the joint should stop
    accel: the acceleration it brakes with
    delay_s: from a new speed command to the joint slowing down (s)
    v_min: caps at or below this return 0
    """
    if d <= 0:
        return 0.0
    a_t = accel * delay_s
    v_cap = -a_t + math.sqrt(a_t ** 2 + 2 * accel * d)
    if v_cap <= v_min:
        return 0.0
    return math.copysign(min(abs(v_des), v_cap), v_des)

