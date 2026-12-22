"""Run a controller against native AI-GP; this host loop does not step physics."""

from contextlib import ExitStack
from dataclasses import asdict, replace
from enum import Enum, auto
import json
import math
from pathlib import Path
import sys
import time

from pymavlink.dialects.v20 import common as mavlink

from miniflight import BodyRates, Vehicle, run
from examples.aigp.monitor import Monitor
from examples.aigp.controllers import BaseController, update_controller
from target.aigp.client import HeartbeatCadence, SimulatorClient
from target.aigp.native import BASE, TARGETS, RacePhase, RaceStateReader, WireRaceReader, launch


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
        self.vehicle = Vehicle(self.client)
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
            finish_deadline = feedback = None
            def read_signals(now):
                nonlocal finish_deadline, feedback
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
                return (state, tuple(packet for packet in packets if not isinstance(packet.data, bytes)),
                        tuple(packet.decoded for packet in packets if isinstance(packet.data, bytes) and packet.decoded is not None),
                        None if self.status is None else replace(self.status, control_time=self.clock.monotonic()))

            def send_command(command):
                now = self.clock.monotonic()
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
