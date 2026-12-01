# Unified pose checkpoint

This stock VQ2 controller uses the carried gate map and quaternion body-rate feedback.
It completed four of 17 powered starts with zero contacts, best 24.484 s. Two additional reset requests never launched.

Follow the [VQ2 setup](../../../README.md). Extract `controller.tar.gz` into an empty directory and install the dependencies in `work/checkpoints/vq2-2026-11-23/controller/checkpoint.json`.
With stock VQ2 Track Practice open, run `./run.sh /path/to/output --laps 0 --wait-for-race` from the extracted directory.
If the simulator stays on the results screen, select Retry to release the next countdown.
