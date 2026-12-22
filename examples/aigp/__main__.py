"""Select an AI-GP arena and a flight program."""

import argparse
from pathlib import Path
import signal
import subprocess
import sys

from examples.aigp.controllers import get_available_controllers, load_controller
from examples.aigp.simulator import AIGPSimulator
from target.aigp.native import TARGETS, VERSIONS, WireRaceReader, launch, prepare


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m examples.aigp", allow_abbrev=False,
                                     description="Run a controller in a native AI-GP arena.")
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument("--list-controllers", action="store_true", help="list controller modules")
    operation.add_argument("target", nargs="?", choices=(*TARGETS, "vq1"))
    parser.add_argument("--controller", help="built-in controller name or importable Python module")
    operation.add_argument("--prepare", choices=VERSIONS, help="extract and configure a simulator without launching it")
    parser.add_argument("--attach", action="store_true", help="control an already running simulator")
    parser.add_argument("--sim", choices=("stock", "lean"), help="stock attaches to an open VQ2 race; lean uses the local adapter")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--headless", action="store_true", help="run offscreen (default with a controller)")
    display.add_argument("--render", action="store_true", help="show the simulator window")
    parser.add_argument("--plot", action="store_true", help="export the trajectory plot, CSV and sources")
    parser.add_argument("--hz", type=float)
    parser.add_argument("--startup-timeout", type=float)
    parser.add_argument("--record", type=Path, help="record this program run for full process replay")
    parser.add_argument("--timesync", action="store_true", help="record native clock exchanges at heartbeat cadence; requires --record")
    argv = list(sys.argv[1:] if argv is None else argv)
    boundary = argv.index("--") if "--" in argv else len(argv)
    args = parser.parse_args(argv[:boundary])
    if args.sim is not None and args.target is None:
        parser.error("--sim requires a target")
    if (args.headless or args.render) and (args.target is None or args.attach or args.sim == "stock"):
        parser.error("display options require a simulator launched by MiniFlight")
    if args.plot and not args.controller:
        parser.error("--plot requires a controller")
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
    if args.headless or (args.controller and not args.attach and not args.render):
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
        if not args.controller:
            with launch(args.target, simulator_args) as process:
                status = process.wait()
            return status if status >= 0 else 128 - status

        monitor = None
        if args.plot:
            from examples.aigp.monitor import Monitor
            monitor = Monitor()
        controller = load_controller(args.controller)
        target = args.target or "vq1.r1"
        if args.record:
            from examples.aigp.flight import rollout
            print(f"Recording: {args.record}", flush=True)
            rollout(args.controller, args.record, target=target, hz=hz, timeout=1, monitor=monitor,
                    controller_type=controller, startup_timeout=startup_timeout, camera=True,
                    attach=args.attach, simulator_args=simulator_args, timesync=args.timesync, wire_race=wire_race)
        else:
            sim = AIGPSimulator(controller, target, hz, startup_timeout=startup_timeout, monitor=monitor)
            if wire_race:
                sim.race_reader = WireRaceReader(sim.client)
            try:
                sim.rollout(attach=args.attach, simulator_args=simulator_args)
            finally:
                if monitor is not None:
                    monitor.export(sim)
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, ValueError, TypeError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f"{error}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
