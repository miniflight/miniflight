# Crossing history

The pilot uses timestamped IMU history to check gate crossings on a single camera-corrected trajectory.
On stock VQ2 it cleared gate 1 on all five powered starts and finished 17/17 twice, in 56.525 s and 56.376 s, with zero contacts. One reset never launched.
[The archive](controller.tar.gz) includes the fixed map, controller, and all attempt outcomes for the two history lengths and camera captures.

Follow the [VQ2 setup](../../../README.md). Extract the archive into an empty directory and install the dependencies from its `work/checkpoints/vq2-2026-11-23/controller/checkpoint.json`.
Open stock VQ2 Track Practice and run `./run.sh /path/to/output --laps 5 --wait-for-race --port 8766`.
If the simulator stays on the results screen, select Retry.
