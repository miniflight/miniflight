"""Rate feedback and motor mixing."""

import math

from miniflight.signals import BodyRates, MotorControls


def motor_control(request: BodyRates, gyro, integral, dt, *, kp, ki, coefficients):
    """One step in FRD rad/s and seconds. Return motor command, torque effort and next integral."""
    torque, integral = rate_control(kp, ki, integral, request.rates, gyro, dt)
    return MotorControls(mix(request.thrust, torque, coefficients)), torque, integral


def rate_control(kp, ki, integral, target, measured, dt):
    """FRD rate PI: rad/s error -> (torque effort, next integral effort).

    kp has units of effort/(rad/s), ki of effort/rad, and dt is seconds.
    The caller owns integral state and handles actuator limits after mixing.
    """
    vectors = (kp, ki, integral, target, measured)
    if any(len(v) != 3 for v in vectors) or not all(math.isfinite(x) for v in vectors for x in v):
        raise ValueError("rate feedback requires finite three-component vectors")
    if any(k <= 0 for k in kp) or any(k < 0 for k in ki) or not math.isfinite(dt) or dt < 0:
        raise ValueError("rate gains and elapsed time are invalid")
    error = tuple(wanted - actual for wanted, actual in zip(target, measured))
    integral = tuple(previous + k * e * dt for previous, k, e in zip(integral, ki, error))
    return tuple(k * e + i for k, e, i in zip(kp, error, integral)), integral


def mix(collective, torque, coefficients):
    """Apply one [collective, roll, pitch, yaw] coefficient row per motor.

    Torque is normalized control effort, not angular rate or N m. Its scale
    and motor order belong to the supplied airframe matrix. Outputs are not
    clipped; the target defines the actuator response and limits.
    """
    request = (collective, *torque)
    rows = tuple(tuple(row) for row in coefficients)
    if len(request) != 4 or not all(math.isfinite(value) for value in request):
        raise ValueError("provide finite collective thrust and three torque efforts")
    if not rows or any(len(row) != 4 or not all(math.isfinite(value) for value in row) for row in rows):
        raise ValueError("provide four finite mixing coefficients per motor")
    return tuple(sum(gain * value for gain, value in zip(row, request)) for row in rows)
