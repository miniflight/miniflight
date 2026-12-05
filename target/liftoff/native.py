"""Launch a local Liftoff bundle alongside the Miniflight Unity plugin."""

from contextlib import contextmanager
from dataclasses import dataclass
import os
from pathlib import Path
import socket
import subprocess

from target.native import stop_process


RUNTIME = Path(__file__).resolve().parent / ".runtime" / "Liftoff"


@dataclass(frozen=True)
class Session:
    process: subprocess.Popen
    pose_file: Path
    race_status_path: Path
    control_port: int


@contextmanager
def launch(directory=RUNTIME, *, run_dir, menu=(), headless=False, simulator_args=()):
    directory = Path(directory).resolve()
    wrapper = directory / "run_bepinex.sh"
    game = directory / "Liftoff.app/Contents/MacOS/Liftoff"
    plugin = directory / "BepInEx/plugins/LiftoffBridge.dll"
    for path in (wrapper, game, plugin):
        if not path.is_file():
            raise FileNotFoundError(path)
    if subprocess.run(["pgrep", "-x", "Liftoff"], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError("Liftoff is already running")
    run = Path(run_dir).resolve()
    run.mkdir(parents=True, exist_ok=True)
    pose, race = run / "pose.jsonl", run / "race-status.jsonl"
    if pose.exists() or race.exists():
        raise FileExistsError(f"Use a fresh Liftoff run directory: {run}")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    env = dict(os.environ, SteamAppId="410340", SteamGameId="410340",
               MINIFLIGHT_CONTROL_PORT=str(port), MINIFLIGHT_LIFTOFF_POSE_FILE=str(pose),
               MINIFLIGHT_RACE_STATUS_FILE=str(race), MINIFLIGHT_LIFTOFF_MENU="|".join(menu))
    bundle = directory / "aigpgate"
    env["MINIFLIGHT_LIFTOFF_GATE_BUNDLE"] = str(bundle) if bundle.is_file() else ""
    command = [str(wrapper), str(game), "-batchmode", "-logFile", str(run / "player.log")]
    if headless:
        command.append("-nographics")
    with (run / "stdout.log").open("wb") as log:
        process = subprocess.Popen([*command, *simulator_args], cwd=game.resolve().parents[3], env=env,
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield Session(process, pose, race, port)
        finally:
            stop_process(process)
