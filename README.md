# miniflight

Python control routines and vehicle adapters for AI-GP and [Liftoff](target/liftoff/README.md).

## First flight

Follow the [AI-GP setup](target/aigp/README.md#setup), then run one demo at a time from the repo root.
Lean mode opens the local simulator directly without a sign-in.

```sh
python -m target.aigp.simulator vq1.r1 --sim lean --controller r1_body_rates
python -m target.aigp.simulator vq2.r2 --sim lean --controller vq2
```

VQ1 follows six published gates. The experimental VQ2 demo starts with an empty
map, estimates the first opening from the camera and IMU, and aims to cross it.
The VQ2 demo exits unsuccessfully if the simulator does not credit that gate.

## Flight programs

`miniflight/` defines timestamped observations, commands, feedback and the loop.
Gyro integration and quaternion arithmetic use only the Python standard library.
Host tools use NumPy for vector and rotation matrix conversions.
`target/` owns external connections, lifecycle, recording and replay.
`racing/` owns perception, map estimation and path planning. The [pilot](racing/pilot.py)
implements `update(state)`. Its [AI-GP adapter](target/aigp/controllers/vq2.py)
keeps simulator pose, track data and race scores out of the program.

The AI-GP [camera + IMU pilot](examples/aigp/experiments/camera_imu/README.md)
uses public sensors and our motor commands; native state is scoring-only.
[The controller model](controller.md) defines the physics, persistent state,
mapping/control loop and accuracy requirements for survey and racing.

`r1_beautiful` is a privileged simulator baseline. It initializes attitude from stationary specific
force and one native heading, then propagates the full rotation with the gyro.
Position, velocity and course/reference remain privileged. The follower computes
PID feedback and sends body rates and thrust; VQ1 supplies rate control, mixing
and physics for that command plane.

The core spine is [`run(receive, update, send, hz=50)`](miniflight/loop.py).
`receive(now)` supplies a tuple of controller inputs, or `None` while waiting.
`update(*inputs)` computes a command; `send(command)` delivers it at the external
system's supported control boundary. Inputs retain their own timestamps.
The adapter owns decoding, calibration, freshness checks, startup and shutdown.
`target/aigp` and `target/liftoff` supply that edge. The core loop works with either target.
`Vehicle` is the program-facing surface for reading signals and issuing commands.
`BaseTarget` is the backend boundary to extend for hardware and later code generation;
compiler lowering is not implemented yet. Live AIGP flights and process replay
use the same `Vehicle` receive and send path.
Programs use `from miniflight import vehicle`, then operations such as
`vehicle.body_rates(...)`. Startup binds one target; shutdown releases it.

The [velocity program](examples/velocity_ned.py) reads `State`, keeps its own
start time, and returns `VelocityNed` commands. It first climbs at least one metre
above its starting position, then requests northward motion for two seconds.
It finishes after requesting zero velocity and observing a new motion sample
below 0.1 m/s. The maneuver must complete within eight device seconds.
It imports no target code.
Its [AIGP wrapper](examples/aigp/velocity_ned.py) waits for native GO, then passes
the state returned by that tick's read to the program.

```sh
python3.11 -m target.aigp.simulator vq1.r1 --controller examples.aigp.velocity_ned
```

Add `--record /tmp/velocity.jsonl` to retain the native process, packets, commands,
and result. Replay it with `python3.11 -m target.aigp.experiments.process_replay /tmp/velocity.jsonl`.

Run the privileged PID baseline with the same setup.

```sh
python -m target.aigp.simulator vq1.r1 --controller r1_beautiful
```

The runner waits for GO, arms, calls the controller at 50 Hz, and sends its
commands. Native finish or Ctrl+C ends control and closes the simulator it launched.

The controller implements `update(telemetry, frames, race_state)`:

- `telemetry`: new MAVLink packets, with original fields and source timestamps.
- `frames`: new camera images. Either tuple can be empty.
- `race_state`: native GO, validity, gate progress, race time, and gate centers.

The runner calls `vehicle.read()` once per tick. Controllers read `vehicle.state`
and retain only their own control history, such as integrals. The target decodes
observations and keeps their separate sample clocks. Return a command, or `None`
while waiting for required startup input.
`BodyRates` uses forward/right/down axes, rad/s, and collective thrust in [0, 1].
Position and velocity commands use north/east/down axes, metres, and m/s.

By default, `r1_beautiful` aims beyond the next gate. A supplied `reference(t)`
returns desired position, velocity, and acceleration for PID to follow.
The current goal is six valid R1 gates in under 10 native seconds, before MPC.

[Setup and targets](target/aigp/README.md) ·
[Write a controller](target/aigp/controllers/README.md) ·
[Commands](target/aigp/docs/vehicle-api.md) ·
[Experiments](target/aigp/experiments/README.md)
