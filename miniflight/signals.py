"""Timestamped observations and commands exchanged with a target."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
import math
from typing import NamedTuple, TYPE_CHECKING

if TYPE_CHECKING:
    import numpy as np


class SampleOrder(Enum):
    FIRST = auto()
    ADVANCING = auto()
    REPEATED = auto()
    REGRESSED = auto()


def sample_order(previous, current):
    if previous is None:
        return SampleOrder.FIRST
    if current > previous:
        return SampleOrder.ADVANCING
    if current == previous:
        return SampleOrder.REPEATED
    return SampleOrder.REGRESSED


class Ned(NamedTuple):
    """North, east, down components; units belong to the containing field."""

    north: float
    east: float
    down: float


class RateSample(NamedTuple):
    time: float  # device seconds
    received_at: float  # host monotonic seconds
    gyro: tuple[float, float, float]  # FRD rad/s


class ImuSample(NamedTuple):
    time: float  # device seconds
    received_at: float  # host monotonic seconds
    acceleration: tuple[float, float, float]  # FRD specific force, m/s²
    gyro: tuple[float, float, float]  # FRD rad/s from the same measurement


class ImuIncrement(NamedTuple):
    """IMU measurements accompanied by their actual integration interval."""

    time: float  # device seconds at the end of the interval
    dt: float  # integration seconds, independent of publication cadence
    acceleration: tuple[float, float, float]  # FRD specific force, m/s²
    gyro: tuple[float, float, float]  # FRD rad/s


class ImuClock(NamedTuple):
    time: float
    published_at: float


class ImuClockPhase(Enum):
    UNOBSERVED = auto()
    FRESH = auto()
    STALE = auto()


@dataclass(frozen=True)
class Motion:
    time: float  # device seconds
    received_at: float  # host monotonic seconds
    position: Ned  # metres in the target's local NED frame
    velocity: Ned  # m/s in the same frame


@dataclass(frozen=True)
class Attitude:
    time: float
    received_at: float
    roll: float  # radians, FRD body relative to local NED
    pitch: float
    yaw: float
    angular_velocity: tuple[float, float, float] | None = None  # FRD rad/s on this sample's clock.


@dataclass(frozen=True)
class MotorOutputs:
    """Reported output channels in target-defined units, not measured RPM."""

    time: float
    received_at: float
    outputs: tuple[float, ...]
    active: int  # channel bitmask


@dataclass(frozen=True)
class Frame:
    id: int
    time_ns: int  # device timestamp
    received_at: float
    bgr: np.ndarray  # pixel storage is supplied by the camera adapter


@dataclass(frozen=True)
class State:
    """Latest accepted observations, each with its own sample clock.

    Device time and host receipt time are separate clocks. Each optional sample
    keeps its own timestamp; dt belongs to the returned IMU observations, not to
    every sensor or control stage. Controller memory is not part of this record.
    """

    time: float | None = None  # device IMU timestamp in seconds
    dt: float = 0.0  # IMU seconds since the previous read; first read is zero
    acceleration: tuple[float, float, float] | None = None  # reported FRD body acceleration, m/s²
    gyro: tuple[float, float, float] | None = None  # FRD body angular velocity, rad/s
    received_at: float | None = None  # IMU receipt time, host monotonic seconds
    frame: Frame | None = None
    motion: Motion | None = None
    attitude: Attitude | None = None
    motors: MotorOutputs | None = None
    imu_samples: tuple[ImuSample, ...] = ()  # New accepted measurements, in arrival order.
    imu_increments: tuple[ImuIncrement, ...] = ()  # New measured integration intervals.
    imu_increment_clock: tuple[float, float] | None = None  # Latest increment's device and host seconds.

    def imu_clock_phase(self, now, max_age):
        if self.imu_increment_clock is None:
            return ImuClockPhase.UNOBSERVED
        age = now - self.imu_increment_clock[1]
        return ImuClockPhase.STALE if age > max_age else ImuClockPhase.FRESH

    @property
    def rate_feedback(self) -> RateSample | None:
        """Measured IMU angular velocity, retaining its sample and receipt clocks."""
        return None if self.time is None or self.received_at is None or self.gyro is None else RateSample(self.time, self.received_at, self.gyro)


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
