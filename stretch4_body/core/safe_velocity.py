import math


def get_safe_velocity_cap(v_des, d, accel, speed_pad_s, v_min, v_meas=0.0):
    """
    Return v_des, capped at the speed the joint can still stop from in the distance d it has left before its limit,
    in the direction of v_des. The joint needs its braking distance at accel, plus a speed pad that grows with speed:
        v^2 / (2 * accel) + v * speed_pad_s = d
    So the joint slows down smoothly as it gets close to the limit. Returns 0 once the cap is down to v_min,
    or when there is no distance left.
    When the measured speed v_meas toward the limit is above the cap, the joint is running ahead of its last commands,
    which the cap on v_des alone does not see. Then the cap is lowered by as much as the joint is over it:
        v_cap - (|v_meas| - v_cap)
    so the joint is pulled back to the cap, harder the further over it is, down to 0 at twice the cap.

    Use one set of units, eg. rad, rad/s and rad/s^2, or m, m/s and m/s^2.
    v_des: requested velocity, signed
    d: distance left to where the joint should stop
    accel: the acceleration it brakes with
    speed_pad_s: extra room per unit of speed (s, i.e. m per m/s or rad per rad/s)
    v_min: caps at or below this return 0
    v_meas: measured velocity, signed. Only counts when it is in the direction of v_des
    """
    if d <= 0:
        return 0.0
    a_k = accel * speed_pad_s
    v_cap = -a_k + math.sqrt(a_k ** 2 + 2 * accel * d)
    if v_cap <= v_min:
        return 0.0
    if v_meas * v_des > 0 and abs(v_meas) > v_cap:
        v_cap = 2 * v_cap - abs(v_meas)
        if v_cap <= v_min:
            return 0.0
    return math.copysign(min(abs(v_des), v_cap), v_des)


def get_brake_velocity(v_curr, v_allowed, v_requested):
    """
    Return the velocity the brake should send for a joint moving at v_curr, or None to leave its last command alone.
    v_allowed: v_curr, capped by the joint's get_safe_velocity()
    v_requested: the last velocity asked for, before any cap

    A joint still slowing down after a stop or a reverse is also over the cap. Sending v_allowed then would undo that
    command and keep the joint moving toward the limit. So the brake only lowers what was asked for.
    """
    if v_curr == v_allowed or v_requested * v_curr <= 0:
        return None
    return math.copysign(min(abs(v_allowed), abs(v_requested)), v_curr)
