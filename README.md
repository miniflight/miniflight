# miniflight

Read and run a flight controller in Python. The simulator supplies measurements
and accepts actuator commands while we develop the hardware adapters.

## One control step

Run this from the repository root with plain Python. Change the requested roll
rate or the measured gyro and inspect the four motor requests.

```python
from miniflight import BodyRates, motor_control
from target.aigp import MOTOR_MIX

request = BodyRates(roll_rate=1.0, thrust=0.5)
gyro = (0.5, 0.0, 0.0)  # rad/s, forward/right/down axes
integral = (0.0, 0.0, 0.0)
motors, torque, integral = motor_control(
    request, gyro, integral, dt=0.02,
    kp=(.025, .025, .03125), ki=(.1, .1, .125), coefficients=MOTOR_MIX,
)
print(torque, integral, motors.outputs)
```

The [control step](miniflight/control.py) reads no clock and performs no I/O.
Carry the returned integral into the next step. The mixer and gains here are
specific to VQ1. The [motor demo](examples/aigp/controllers/r1_motors.py) uses
this same function to drive four simulated motors.

For the roll request above, the left motors get `0.5135` and the right motors
get `0.4865`. Set the measured roll rate to `1.0` and rerun with a fresh integral.
All four requests become `0.5`.

## Fly and replay

Follow the [AI-GP setup](target/aigp/README.md#setup) first. Lean mode launches
the local simulator without a sign-in. Use a new recording path for each flight.

```sh
python -m examples.aigp vq1.r1 --sim lean --controller r1_motors --record /tmp/motors.jsonl
python -m examples.aigp.process_replay /tmp/motors.jsonl
```

VQ1 supplies pose and gate locations to the example pilot. MiniFlight takes
its requested rates and the measured gyro, computes four motor commands and
sends them to the simulator. The simulator owns physics and the race score.
Controller runs are offscreen by default. Add `--render` to watch the simulator.
Use `--plot` to save a trajectory PNG, a CSV and the source metadata.
Recording and replay work without the plot.

The recording includes the rate request, measured gyro, integration interval,
torque, integral and motor outputs. Replay checks the commands against the
original inputs without launching the simulator. After a controller change,
fly again to see how the vehicle responds.

## Find your way around

| File | What to change |
| --- | --- |
| [signals.py](miniflight/signals.py) | Sensor samples, timestamps and commands |
| [estimate.py](miniflight/estimate.py) | Accelerometer filtering, gravity alignment and gyro integration |
| [control.py](miniflight/control.py) | Position and velocity feedback, rate control and motor mixing |
| [vehicle.py](miniflight/vehicle.py) | The receive, update and send loop |

A [target](target/__init__.py) reads sensors and sends commands. Each
[control tick](miniflight/vehicle.py) uses one state snapshot, which can
contain several IMU samples. A portable program implements `update(state)`. An
[AI-GP controller](examples/aigp/controllers/README.md) can also use raw packets,
frames and race events. Each program keeps its own history.

A pilot can request rates directly or use position feedback to compute them.
[Liftoff](target/liftoff/README.md) accepts rates. [AI-GP](target/aigp/README.md)
can also take individual motor commands from the Python mixer.

`from miniflight import vehicle` gives you an unbound vehicle for interactive
use. The AI-GP runner and controller replay each use a separate `Vehicle` instance.

Body rates are in rad/s about forward, right and down axes. Positions and
velocities are north, east and down in metres and m/s.

## Other examples

Run one at a time with the same setup.

```sh
python -m examples.aigp vq1.r1 --sim lean --controller r1_body_rates
python -m examples.aigp vq1.r1 --sim lean --controller r1_beautiful
python -m examples.aigp vq1.r1 --sim lean --controller examples.aigp.velocity_ned
python -m examples.aigp vq2.r2 --sim lean --controller vq2
```

- `r1_body_rates` delegates rate stabilization and mixing to VQ1.
- `r1_beautiful` integrates gyro readings after taking its initial heading from VQ1.
- The [velocity program](examples/velocity_ned.py) climbs one metre, flies north for two seconds and brakes.
- The experimental [VQ2 pilot](examples/aigp/racing/pilot.py) starts with an empty map and uses camera and IMU feedback. The demo fails if the simulator does not credit the first gate.

[Write a controller](examples/aigp/controllers/README.md) ·
[Commands](target/aigp/docs/vehicle-api.md) ·
[Experiments](examples/aigp/experiments/README.md) ·
[Camera and IMU research](examples/aigp/experiments/camera_imu/README.md) ·
[Racing model](controller.md)
