# MonoRace on stock VQ2

This checkpoint flew **18.181 s, 17/17, zero contacts** with a monocular camera, IMU, a carried map and four direct motor commands. The earlier five-start batch with the same actor and map ran **3/5** clean sub-20 laps. In the reference batch, start 1 hit an obstacle and start 3 was stopped while waiting for a fresh countdown.
The [archive from the recorded flight](https://github.com/miniflight/miniflight/blob/5faeaebf090d5723e26e9870bbab9a994c761a53/examples/aigp/vq2-monorace/controller.tar.gz) preserves the original source hashes.

Extract `controller.tar.gz` into an empty directory. From there, run `python3.11 -m pip install -r requirements.txt` in a virtual environment, then `python3.11 run.py` to verify the files and replay the recorded actor decisions.

Open **AI-GP VQ2 Track Practice** in the official simulator, then run `python3.11 run.py --run ./new-run --starts 5`. Pitwall uses port 8766. If the simulator stays on the result screen, click **Retry**. The archive includes the wire audit in `verification.json` and the [TU Delft MonoRace release](https://github.com/tudelft/optimal_quad_control_RL/tree/a2rl2025) license.

## Resume on another Mac

Install Python 3.11, Git LFS and Game Porting Toolkit as described in the [AI-GP setup](../../../target/aigp/README.md#setup).

```sh
git lfs install
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/miniflight/miniflight.git
cd miniflight
git lfs pull --include="target/aigp/archives/vq2.tar.xz" --exclude=""
bash examples/aigp/vq2-monorace/resume.sh setup
bash examples/aigp/vq2-monorace/resume.sh sim
```

Setup uses the original checkpoint from Git and checks all 907 recorded motor decisions. It extracts the checked VQ2 archive for stock startup. In FlightSim, sign in and select **VQ2 Track Practice**. Start the pilot from the clone in a second terminal.

```sh
bash examples/aigp/vq2-monorace/resume.sh pilot
```

The pilot repeats laps with automatic resets. Pass a count after `pilot` for a finite batch. The runner prints the log directory and serves [Pitwall](http://127.0.0.1:8766/). Click **Retry** if FlightSim stays on its results screen.

## Reliability handoff

The original actor went 2/45 clean on November 30, including the uploaded **18.787 s** lap. [Run evidence](evidence-2026-11-30.tar.gz) contains the saved outcomes, representative MAVLink traces, camera frame timestamps, and gate estimates. The next measurement is to compare packet arrivals on the loopback interface with the pilot's poll times. The observed gaps can come from FlightSim or from delayed reads. Keep the actor and map fixed when measuring a change.

After setup, extract the evidence and run the checkpoint's launch timing audit.

```sh
runtime=target/aigp/.runtime/monorace
mkdir -p "$runtime/evidence"
tar -xzf examples/aigp/vq2-monorace/evidence-2026-11-30.tar.gz -C "$runtime/evidence"
"$runtime/venv/bin/python" "$runtime/controller/work/vq2-reliability-2026-11-23/go_audit.py" "$runtime/evidence/original"
```
