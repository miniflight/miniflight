"""Run a controller against native AI-GP; this host loop does not step physics."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict, replace
from enum import Enum, auto
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

from pymavlink.dialects.v20 import common as mavlink

from miniflight import BodyRates, vehicle
from miniflight.loop import run
from target.aigp.monitor import Monitor
from target.aigp.controllers import BaseController, get_available_controllers, load_controller, update_controller
from target.aigp.client import HeartbeatCadence, SimulatorClient
from target.aigp.native import BASE, TARGETS, VERSIONS, RacePhase, RaceStateReader, WireRaceReader, launch, prepare


FINISH_WAIT_SECONDS = 5.0


class RolloutPhase(Enum):
    NEW = auto()
    WAITING_FOR_PEER = auto()
    CONTROLLER_READY = auto()
    WAITING_FOR_FINISH = auto()
    CLOSED = auto()


class ArmPhase(Enum):
    IDLE = auto()
    ARM_REQUESTED = auto()
    DISARMING = auto()
    DISARMED = auto()
    DISARM_UNCONFIRMED = auto()


class AIGPSimulator:
    """Run one controller; own its connection, clock, and race lifecycle."""

    def __init__(self, controller, target="vq1.r1", hz=50.0,
                 timeout=1.0, startup_timeout=120.0, client=None, race_status_path=None, monitor_path=None,
                 race_reader=None, clock=time, finish_before=None, launcher=launch, race_status_timeout=None,
                 imu_loss_timeout=None):
        if not math.isfinite(hz) or not 0 < hz < 100:
            raise ValueError("hz must be positive and below 100 (VQ1 specification)")
        race_status_timeout = timeout if race_status_timeout is None else race_status_timeout
        imu_loss_timeout = timeout if imu_loss_timeout is None else imu_loss_timeout
        if not all(math.isfinite(value) and value > 0 for value in (timeout, startup_timeout, race_status_timeout, imu_loss_timeout)):
            raise ValueError("timeouts must be positive and finite")
        if imu_loss_timeout < timeout:
            raise ValueError("IMU loss timeout must cover the permitted feedback age")
        if finish_before is not None and (not math.isfinite(finish_before) or finish_before <= 0):
            raise ValueError("finish deadline must be positive and finite")
        if target not in TARGETS:
            raise ValueError(f"unsupported simulator: {target}")
        if target not in getattr(controller, "targets", TARGETS):
            raise ValueError(f"this controller does not support {target}")
        self.create_controller = controller
        self.controller = None
        self.target = target
        self.hz = hz
        self.clock = clock
        self.launcher = launcher
        self.timeout = timeout
        self.imu_loss_timeout = imu_loss_timeout
        self.race_status_timeout = race_status_timeout
        self.finish_before = finish_before
        self.startup_timeout = startup_timeout
        self.client = SimulatorClient() if client is None else client
        self.vehicle = vehicle
        self.monitor = Monitor()
        self.monitor_path = Path(monitor_path) if monitor_path is not None else BASE / ".runtime/rollouts" / f"{target}-{time.time_ns()}.png"
        self.status = None
        self.race_status_path = race_status_path or self.default_race_status_path(target)
        self.race_reader = race_reader
        self.arm_phase = ArmPhase.IDLE
        self.phase = RolloutPhase.NEW

    @staticmethod
    def default_race_status_path(target):
        return BASE / ".runtime" / TARGETS[target][0] / "race-status.jsonl"

    def rollout(self, attach=False, simulator_args=()):
        """Run once; confirmed race status enables control, IMU loss ends it."""
        if self.phase is not RolloutPhase.NEW:
            raise RuntimeError("create a fresh controller and simulator for each rollout")
        self.phase = RolloutPhase.WAITING_FOR_PEER
        with ExitStack() as cleanup:
            cleanup.callback(setattr, self, "phase", RolloutPhase.CLOSED)
            self.vehicle.bind(self.client)
            cleanup.callback(self.vehicle.disconnect)
            self.vehicle.connect()
            process = cleanup.enter_context(self.launcher(self.target, simulator_args, attach=attach,
                                                   race_status_path=self.race_status_path))
            race_reader = self.race_reader if self.race_reader is not None else RaceStateReader(self.race_status_path, self.race_status_timeout)
            if self.race_reader is None:
                cleanup.callback(race_reader.close)
            cleanup.callback(self.stop)
            now = self.clock.monotonic()
            heartbeat = HeartbeatCadence()
            startup_deadline = now + self.startup_timeout
            finish_deadline = None
            def read_signals(now):
                nonlocal finish_deadline
                state = self.vehicle.read(timeout=0)
                feedback = None if state is None else state.rate_feedback
                packets = self.client.packets
                if state is not None and state.motion is not None and (not self.monitor.motion or state.motion != self.monitor.motion[-1]):
                    self.monitor.observe(state.motion)
                heartbeat.send_if_due(self.client, now)
                if self.phase is RolloutPhase.WAITING_FOR_PEER and self.client.connected:
                    self.controller = self.create_controller()
                    if not isinstance(self.controller, BaseController) or self.target not in getattr(self.controller, "targets", TARGETS):
                        raise TypeError("create a BaseController that supports the selected target")
                    self.phase = RolloutPhase.CONTROLLER_READY
                now = self.clock.monotonic()
                checked_at = self.read_race(race_reader.poll())
                if checked_at is not None:
                    now = checked_at
                race_phase = self.race_phase
                if race_phase is not RacePhase.FINISHED and process is not None and (exit_code := process.poll()) is not None:
                    raise RuntimeError(f"simulator exited with status {exit_code}")
                if race_phase in (RacePhase.UNOBSERVED, RacePhase.WAITING_FOR_GO):
                    if now >= startup_deadline:
                        raise TimeoutError("race never reported GO before the startup deadline")
                # Stop producing commands when feedback ages out. A brief transport gap can end on the next read.
                if (race_phase is RacePhase.RUNNING
                        and self.phase is RolloutPhase.CONTROLLER_READY
                        and feedback is not None and now - feedback.received_at >= self.timeout):
                    if now - feedback.received_at < self.imu_loss_timeout:
                        return None
                    self.stop()
                    finish_deadline = now + FINISH_WAIT_SECONDS
                    self.phase = RolloutPhase.WAITING_FOR_FINISH
                if self.phase is RolloutPhase.WAITING_FOR_FINISH and race_phase is not RacePhase.FINISHED:
                    if now >= finish_deadline:
                        raise TimeoutError(f"no fresh IMU; no native finish after {FINISH_WAIT_SECONDS:g}s; last race: {self.status}")
                    return None
                if self.phase is RolloutPhase.WAITING_FOR_PEER:
                    return None
                return (tuple(packet for packet in packets if not isinstance(packet.data, bytes)),
                        tuple(packet.decoded for packet in packets if isinstance(packet.data, bytes) and packet.decoded is not None),
                        None if self.status is None else replace(self.status, control_time=self.clock.monotonic()))

            def send_command(command):
                now = self.clock.monotonic()
                state = self.vehicle.state
                feedback = None if state is None else state.rate_feedback
                checked_at = self.read_race(race_reader.poll())  # A slow controller cannot hide a new invalidation.
                if self.race_phase is RacePhase.FINISHED:
                    raise StopIteration
                if checked_at is None:
                    return
                if command is None or feedback is None:
                    if self.arm_phase is ArmPhase.ARM_REQUESTED:
                        raise ValueError("controller returned no command after starting")
                    if now >= startup_deadline:
                        raise TimeoutError("controller did not receive its required startup telemetry")
                    return
                feedback_age = checked_at - feedback.received_at
                if feedback_age > self.timeout:
                    if feedback_age < self.imu_loss_timeout:
                        return
                    raise TimeoutError("controller returned a command for stale IMU telemetry")
                if self.arm_phase is ArmPhase.IDLE:
                    self.vehicle.validate(command)
                    self.arm_phase = ArmPhase.ARM_REQUESTED
                    self.vehicle.arm()
                self.vehicle.send(command)
                if self.controller.command_sent is not None:
                    self.controller.command_sent(command)

            try:
                run(read_signals, lambda *signals: update_controller(self.controller, *signals), send_command, hz=self.hz, clock=self.clock)
            except StopIteration:
                self.read_race(race_reader.poll())
                required = getattr(self.controller, "required_gates", 0)
                credited = self.status.active_gate_index if self.status is not None else 0
                if credited < required:
                    raise RuntimeError(f"incomplete flight: simulator credited {credited}/{required} gates")
                return self.status if self.race_phase is RacePhase.FINISHED else None

    def save_monitor(self):
        self.monitor.save(self.monitor_path.with_suffix(".csv"))
        race = self.status
        wire_race = isinstance(getattr(self.race_reader, "reader", self.race_reader), WireRaceReader)
        motion_source = getattr(self.client, "motion_source", "MAVLink.LOCAL_POSITION_NED (privileged)")
        motion_clock = getattr(self.client, "motion_clock", "LOCAL_POSITION_NED.time_boot_ms / 1000 (seconds)")
        with self.monitor_path.with_suffix(".sources.json").open("x") as output:
            json.dump(dict(target=self.target, hz=self.hz, position_samples=len(self.monitor.motion),
                           position_source=motion_source,
                           position_frame="local NED metres; velocity in m/s",
                           device_time=motion_clock,
                           host_received_at="Packet.received_at (host monotonic seconds)",
                           reference_source="target/aigp/config/race.lua: mesh bounds centers (privileged)",
                           reference_frame="local NED metres relative to starting grid",
                           race_source="public MAVLink" if wire_race else "target/aigp/config/race.lua: engine observations (privileged)",
                           race_clock="game seconds; received_at is host monotonic receipt time",
                           clocks_synchronized=False, race_state=None if race is None else asdict(race)), output, indent=2)
        outcome = "not observed" if race is None else f"completed={race.completed}, valid={race.valid}, gate={race.active_gate_index}"
        self.monitor.plot(self.monitor_path, () if race is None else race.gate_centers,
                          title=f"{self.target}: {motion_source}\nRace: {outcome}",
                          reference_label="Lua mesh bounds centers (privileged)")
        print(f"Rollout plot: {self.monitor_path}", flush=True)

    @property
    def race_phase(self):
        return RacePhase.UNOBSERVED if self.status is None else self.status.phase

    def read_race(self, arrivals):
        for state in arrivals:
            previous, self.status = self.status, state
            if state.phase is RacePhase.INVALID:
                raise RuntimeError(f"native race is invalid: {state}")
            if previous is not None and previous.started and (not state.started or state.active_gate_index < previous.active_gate_index):
                raise RuntimeError("native race reset during control")
        checked_at = self.clock.monotonic() if self.race_phase is RacePhase.RUNNING else None
        if checked_at is not None and checked_at - self.status.received_at > self.race_status_timeout:
            raise TimeoutError("native race state is stale")
        if self.status is not None and self.status.started and self.finish_before is not None:
            race_time = self.status.finish_time_seconds if self.status.completed else self.status.time_seconds
            if race_time >= self.finish_before or (self.status.completed and race_time < 0):
                raise TimeoutError(f"native finish must be before {self.finish_before:g}s")
        return checked_at

    def stop(self):
        if self.arm_phase is not ArmPhase.ARM_REQUESTED:
            return
        self.arm_phase = ArmPhase.DISARMING
        try:
            self.vehicle.send(BodyRates())
        finally:
            self._disarm()

    def _disarm(self):
        try:
            requested_at = self.clock.monotonic()
            self.vehicle.disarm()
            deadline = requested_at + FINISH_WAIT_SECONDS
            while self.clock.monotonic() < deadline:
                self.vehicle.read(timeout=.02)
                heartbeat = self.client.telemetry.get("HEARTBEAT")
                if (heartbeat is not None and heartbeat._host_received_at > requested_at
                        and not heartbeat.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                    self.arm_phase = ArmPhase.DISARMED
                    break
            else:
                # Preserve the flight failure if cleanup also loses feedback.
                if sys.exception() is None or isinstance(sys.exception(), StopIteration):
                    raise TimeoutError("native disarm was not confirmed")
        finally:
            if self.arm_phase is ArmPhase.DISARMING:
                self.arm_phase = ArmPhase.DISARM_UNCONFIRMED


def main(argv=None):
    parser = argparse.ArgumentParser(prog="simulator.py", allow_abbrev=False,
                                     description="Run a direct AI-GP arena; training/qualification selection is not implemented.")
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--list-controllers", action="store_true", help="list controller modules")
    operation.add_argument("target", nargs="?", choices=(*TARGETS, "vq1"))
    parser.add_argument("--controller", help="built-in controller name or importable Python module")
    operation.add_argument("--prepare", choices=VERSIONS, help="extract and configure a simulator without launching it")
    parser.add_argument("--attach", action="store_true", help="control an already running simulator")
    parser.add_argument("--sim", choices=("stock", "lean"), help="stock attaches to an open VQ2 race; lean uses the local adapter")
    parser.add_argument("--headless", action="store_true", help="render the launched simulator offscreen")
    parser.add_argument("--hz", type=float)
    parser.add_argument("--startup-timeout", type=float)
    parser.add_argument("--record", type=Path, help="record this program run for full process replay")
    parser.add_argument("--timesync", action="store_true", help="record native clock exchanges at heartbeat cadence; requires --record")
    argv = list(sys.argv[1:] if argv is None else argv)
    boundary = argv.index("--") if "--" in argv else len(argv)
    args = parser.parse_args(argv[:boundary])
    if args.sim is not None and args.target is None:
        parser.error("--sim requires a target")
    if args.headless and (args.target is None or args.attach or args.sim == "stock"):
        parser.error("--headless requires a simulator launched by Miniflight")
    if args.sim == "stock":
        if args.target not in ("vq2.r1", "vq2.r2"):
            parser.error("--sim stock requires a VQ2 target")
        args.attach = True
    if args.attach and (args.list_controllers or args.prepare):
        parser.error("--attach applies to a simulator target")
    if not (args.target or args.attach or args.list_controllers or args.prepare):
        parser.error("choose a target, --attach, --prepare, or --list-controllers")
    if args.list_controllers:
        print("\n".join(get_available_controllers()))
        return 0
    if args.timesync and args.record is None:
        parser.error("--timesync requires --record")
    simulator_args = argv[boundary + 1:]
    if args.headless:
        simulator_args.insert(0, "-RenderOffScreen")
    if args.prepare:
        if args.controller or simulator_args or args.hz is not None or args.startup_timeout is not None or args.record:
            parser.error("--prepare cannot be combined with run options")
        prepare(args.prepare)
        return 0
    if args.target == "vq1":
        args.target = "vq1.r1"
    if args.attach and (simulator_args or args.startup_timeout is not None or not args.controller):
        parser.error("--attach requires --controller and no simulator arguments")
    if not args.controller and (args.hz is not None or args.startup_timeout is not None or args.record):
        parser.error("--hz, --startup-timeout and --record require --controller")
    wire_race = args.sim != "lean" and args.attach and args.target in ("vq2.r1", "vq2.r2")
    hz = 50.0 if args.hz is None else args.hz
    startup_timeout = 120.0 if args.startup_timeout is None else args.startup_timeout

    def stop(signum, frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGHUP, stop)
    try:
        if args.record:
            from target.aigp.experiments.flight import rollout
            print(f"Recording: {args.record}", flush=True)
            rollout(args.controller, args.record, target=args.target or "vq1.r1", hz=hz, timeout=1,
                    controller_type=load_controller(args.controller),
                    startup_timeout=startup_timeout, camera=True, attach=args.attach, simulator_args=simulator_args,
                    timesync=args.timesync, wire_race=wire_race)
        elif args.controller:
            controller = load_controller(args.controller)
            sim = AIGPSimulator(controller, args.target or "vq1.r1", hz, startup_timeout=startup_timeout)
            if wire_race:
                sim.race_reader = WireRaceReader(sim.client)
            try:
                sim.rollout(attach=args.attach, simulator_args=simulator_args)
            finally:
                sim.save_monitor()
        else:
            with launch(args.target, simulator_args) as process:
                status = process.wait()
            return status if status >= 0 else 128 - status
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, ValueError, TypeError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
