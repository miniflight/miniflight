"""Flight commands and one rate-control step from measured gyro to motor requests."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BodyRates:
    """FRD body rates in rad/s and collective thrust in [0, 1]."""

    roll_rate: float = 0.0
    pitch_rate: float = 0.0
    yaw_rate: float = 0.0
    thrust: float = 0.0

    @property
    def rates(self):
        return self.roll_rate, self.pitch_rate, self.yaw_rate

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (*self.rates, self.thrust)):
            raise ValueError("body rates and thrust must be finite")
        if not 0.0 <= self.thrust <= 1.0:
            raise ValueError("thrust must be between 0 and 1")


@dataclass(frozen=True)
class PositionNed:
    """Local NED position in metres; the target closes the position loop."""

    north: float
    east: float
    down: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.north, self.east, self.down)):
            raise ValueError("NED setpoints must be finite")


@dataclass(frozen=True)
class VelocityNed:
    """Local NED velocity in m/s; the target closes the velocity loop."""

    north: float
    east: float
    down: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.north, self.east, self.down)):
            raise ValueError("NED setpoints must be finite")


@dataclass(frozen=True)
class MotorControls:
    """Motor input values in target order; the target defines their scale and limits."""

    outputs: tuple[float, ...]

    def __post_init__(self):
        outputs = tuple(self.outputs)
        if not outputs or any(not math.isfinite(v) for v in outputs):
            raise ValueError("motor controls must be nonempty and finite")
        object.__setattr__(self, "outputs", outputs)


Command = BodyRates | PositionNed | VelocityNed | MotorControls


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
