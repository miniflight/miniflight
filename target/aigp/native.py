"""Install and own native AI-GP, including its race-state observations."""

from contextlib import contextmanager
from dataclasses import dataclass
from enum import Enum, auto
import fcntl
import hashlib
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time

from miniflight import Ned
from target.diagnostics import JsonLines, ReaderPhase
from target.native import stop_process as _stop_process


BASE = Path(__file__).resolve().parent
BINARIES = Path("FlightSim/Binaries/Win64")
SHIPPING = BINARIES / "DCGame-Win64-Shipping.exe"
PAK = Path("FlightSim/Content/Paks/FlightSim-WindowsNoEditor.pak")
REQUIRED = (SHIPPING, BINARIES / "dwmapi.dll", BINARIES / "UE4SS.dll", PAK)
VERSIONS = {
    "vq1": (Path("AI-GP Simulator v1.0.3391-VQ1/AIGP_VQ1_3391"),
            "3a6923f2207a45bf64345b096d2bbd2a789916e32d1fb55beb15417b23003122"),
    "vq2": (Path("AI-GP Simulator v1.0.3391-VQ2/AIGP_VQ2_3391"),
            "3d6527764f43862ad7860694f0783c6f4332eb87b8ccad7bd4c2bb376ce0702e"),
}

TARGETS = {
    "vq1.r1": ("vq1", "r1", "MAP_anduril_master"),
    "vq2.r1": ("vq2", "r1", "MAP_anduril_master"),
    "vq2.r2": ("vq2", "r2", "MAP_arsenal_master"),
}


class RacePhase(Enum):
    UNOBSERVED = auto()
    WAITING_FOR_GO = auto()
    RUNNING = auto()
    FINISHED = auto()
    INVALID = auto()


@dataclass(frozen=True)
class NativeRaceState:
    """Race observations in game time, with host monotonic receipt time.
    """

    started: bool  # GameStateRaceBase.HasRaceStarted()
    valid: bool | None  # The stock race packet omits validity.
    completed: bool  # Local PlayerStateRaceBase.bRaceCompleted
    time_seconds: float  # GameStateRaceBase.GetRaceTime(), not host elapsed time
    active_gate_index: int  # Local PlayerStateRaceBase.ActiveGateSequentialId
    finish_time_seconds: float  # Local PlayerStateRaceBase.GetCompletedRaceTotalTime()
    received_at: float  # Host monotonic receipt
    gate_centers: tuple[Ned, ...] = ()  # Native mesh bounds centers, local NED metres, sequential order.
    control_time: float | None = None  # Host monotonic time of the control call, recorded for replay.

    def __post_init__(self):
        if any(type(value) is not bool for value in (self.started, self.completed)):
            raise ValueError("native race flags must be booleans")
        if self.valid is not None and type(self.valid) is not bool:
            raise ValueError("reported race validity must be boolean")
        if not all(math.isfinite(value) for value in (self.time_seconds, self.finish_time_seconds, self.received_at)):
            raise ValueError("native race clocks must be finite")
        if self.control_time is not None and (not math.isfinite(self.control_time) or self.control_time < self.received_at):
            raise ValueError("control time must be finite and follow the race receipt")
        if type(self.active_gate_index) is not int:
            raise ValueError("native gate index must be an integer")
        centers = tuple(Ned(*center) for center in self.gate_centers)
        if not all(math.isfinite(value) for center in centers for value in center):
            raise ValueError("native gate centers must be finite")
        object.__setattr__(self, "gate_centers", centers)

    @property
    def phase(self):
        if self.valid is False:
            return RacePhase.INVALID
        if self.completed:
            return RacePhase.FINISHED
        return RacePhase.RUNNING if self.started else RacePhase.WAITING_FOR_GO


class WireRaceReader:
    """Read stock race status from the simulator client's public telemetry."""

    def __init__(self, client):
        self.client = client
        self.previous = None
        self.start = None

    def poll(self):
        race = self.client.race_telemetry
        if race is None or race is self.previous:
            return ()
        previous, self.previous = self.previous, race
        boot, start = race.sim_boot_time_ms, race.race_start_boot_time_ms
        if self.start is not None and (start != self.start or boot < previous.sim_boot_time_ms):
            raise RuntimeError("native race reset during control")
        started = 0 <= start <= boot
        finish = race.race_finish_time_ns * 1e-9 if started and race.race_finish_time_ns >= 0 else -1.0
        if started and self.start is None:
            # Wait for a GO observed across two packets. Attaching mid-race does not arm.
            if (previous is None or previous.race_start_boot_time_ms != start
                    or previous.sim_boot_time_ms >= start or race.active_gate_index or finish >= 0):
                return ()
            self.start = start
        elapsed = (boot - start) * .001 if started else 0.0
        return (NativeRaceState(started, None, finish >= 0, finish if finish >= 0 else elapsed,
                                race.active_gate_index, finish, race.received_at),)


class RaceStateReader(JsonLines):
    def __init__(self, path, timeout=1.0):
        super().__init__(path)
        self.timeout = timeout
        self.gate_centers = ()

    def poll(self):
        initial = self.phase is ReaderPhase.WAITING_FOR_FILE
        if initial:
            try:
                if time.time() - self.path.stat().st_mtime > self.timeout:
                    return ()  # An old file cannot authorize an attached run.
            except FileNotFoundError:
                return ()
        states = []
        for data in self._records():
            if "gate_centers" in data:
                self.gate_centers = data["gate_centers"]
                continue
            if initial:
                states.clear()  # Attach to the latest state, not previous race epochs.
            states.append(NativeRaceState(**data, gate_centers=self.gate_centers, received_at=time.monotonic()))
        return tuple(states)


class InstallPhase(Enum):
    ABSENT = auto()
    INCOMPLETE = auto()
    READY = auto()


def _install_phase(sim, stamps):
    if not sim.exists():
        return InstallPhase.ABSENT
    marker = sim / ".installed"
    if (marker.is_file() and marker.read_text() in stamps
            and all((sim / path).is_file() for path in REQUIRED)):
        return InstallPhase.READY
    return InstallPhase.INCOMPLETE


def prepare(version, base=BASE):
    """Verify and extract the selected tar archive once, then copy its three config files."""
    root, legacy_stamp = VERSIONS[version]
    parts = [line.split() for line in (base / "archives/SHA256SUMS").read_text().splitlines()
             if line.strip() and line.split()[-1] == f"{version}.tar.xz"]
    expected, filename = parts[0]
    stamp = hashlib.sha256(repr(parts).encode()).hexdigest()
    runtime = base / ".runtime"
    sim = runtime / version
    phase = _install_phase(sim, (stamp, legacy_stamp))
    if phase is InstallPhase.INCOMPLETE:
        raise FileExistsError(f"Incomplete {sim}; move it aside before preparing again")
    if phase is InstallPhase.ABSENT:
        archive = base / "archives" / filename
        if not archive.is_file() or (archive.stat().st_size < 1024 and archive.read_bytes().startswith(b"version https://git-lfs")):
            raise FileNotFoundError(f"Missing simulator archive. Run git lfs pull --include=target/aigp/archives/{filename}")
        print(f"{version}: verifying and extracting {filename} on first launch", flush=True)
        if sha256(archive) != expected:
            raise ValueError(f"Checksum mismatch: {filename}")
        runtime.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix=f"{version}-install-", dir=runtime) as temporary:
            with tarfile.open(archive, "r:xz") as source:
                source.extractall(temporary, filter="data")
            extracted = Path(temporary) / root
            if not all((extracted / path).is_file() for path in REQUIRED):
                raise ValueError(f"{filename} is missing required simulator files")
            (extracted / ".installed").write_text(stamp)
            extracted.rename(sim)
    for name, relative in {
        "main.lua": BINARIES / f"Mods/Direct{version.upper()}/Scripts/main.lua",
        "mods.txt": BINARIES / "Mods/mods.txt",
        "UE4SS-settings.ini": BINARIES / "UE4SS-settings.ini",
    }.items():
        destination = sim / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(base / "config" / version / name, destination)
        if name == "main.lua":
            with destination.open("a") as script:
                script.write("\n" + (base / "config/race.lua").read_text())
    return sim


def sha256(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def wine_commands():
    if sys.platform not in ("darwin", "linux"):
        raise RuntimeError("the runner requires macOS or Linux")
    configured = os.environ.get("WINE")
    default = ("/Applications/Game Porting Toolkit.app/Contents/Resources/wine/bin/wine64"
               if sys.platform == "darwin" else "wine64")
    wine = shutil.which(configured or default)
    if wine is None and not configured and sys.platform == "linux":
        wine = shutil.which("wine")
    if wine is None:
        raise FileNotFoundError("Wine not found; install it or set WINE to its executable")
    server = os.environ.get("WINESERVER", str(Path(wine).with_name("wineserver")))
    server = shutil.which(server)
    if server is None and not configured and "WINESERVER" not in os.environ and sys.platform == "linux":
        server = shutil.which("wineserver")
    if server is None:
        raise FileNotFoundError("wineserver not found; set WINESERVER to the matching executable")
    return wine, server


@contextmanager
def launch(target, simulator_args=(), attach=False, race_status_path=None):
    """Start a direct arena race; official training/qualification is not selected."""
    if target not in TARGETS:
        raise ValueError(f"unsupported simulator: {target}")
    if attach:
        print("event: external; training/qualification is unverified", flush=True)
        yield None
        return
    # Refuse an existing simulator before touching its Wine prefix.
    for port in (14560, 5601):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind(("127.0.0.1", port))
            except OSError as error:
                raise OSError(f"UDP {port} is in use; stop the existing simulator first") from error
    wine, server = wine_commands()
    version, round_name, level = TARGETS[target]
    prefix = BASE / ".runtime" / f"{version}-wine"
    prefix.mkdir(parents=True, exist_ok=True)
    with (prefix / ".runner.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f"{version} is already running") from None
        sim = prepare(version, BASE)
        race_status_path = sim / "race-status.jsonl" if race_status_path is None else Path(race_status_path)
        race_status_path.write_text("")  # A previous process cannot authorize this race.
        env = dict(os.environ, WINEPREFIX=str(prefix), WINEDLLOVERRIDES="dwmapi=n,b;winegstreamer=")
        env["MINIFLIGHT_RACE_STATUS_FILE"] = "Z:" + str(race_status_path.resolve())
        if version == "vq2":
            env["MINIFLIGHT_VQ2_MODE"] = round_name  # r1/r2 course, not a flight mode.
        if sys.platform == "darwin":
            env["WINE_DO_NOT_CREATE_DXGI_DEVICE_MANAGER"] = "1"
        command = [wine, str(sim / SHIPPING), f"/Game/levelsMaster/{level}?game=/Script/DCGame.GameModeRaceBase",
                   "-windowed", "-ResX=1280", "-ResY=720", "-nosound", "-NoSplash", *simulator_args]
        def stop_wine():
            stopped = subprocess.run([server, "-k"], env=env, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, timeout=10)
            if stopped.returncode not in (0, 1):  # Wine returns 1 when no server is running.
                stopped.check_returncode()

        try:
            stop_wine()
            print(f"{target}: starting direct arena; no training/qualification event selected", flush=True)
            process = subprocess.Popen(command, cwd=sim, env=env, start_new_session=True)
        except BaseException:
            stop_wine()
            raise
        try:
            yield process
        finally:
            # Also clean up when Wine starts children but its launcher exits.
            try:
                stop_wine()
            finally:
                _stop_process(process)
                print(f"{target}: stopped", flush=True)
