# Classical racing experiments

Give each experiment a filename such as `exp010_predictive_contour.py`. Export `Controller` from its first commit. Keep a flown version available for comparison when testing a different control law.

Run `python -m target.aigp.simulator --list-controllers` to see the modules. The picker accepts the filename without `.py`, such as `exp010_predictive_contour`. Use the grouped name if two files share a name.

The clocked experiments take a trajectory, a vehicle configuration, a body-rate calibration and a function that supplies the current pose and velocity. Stock Practice supplies those inputs when it constructs a controller for a lap.

- [exp005](exp005_clocked_reference.py) follows a timed position and attitude trajectory.
- [exp006](exp006_contour_clock.py) projects the estimated position onto the path and tracks schedule lag.
- [exp007](exp007_axial_drag.py) includes drag along the body thrust axis.
- [exp008](exp008_aperture_feedback.py) applies bounded feedback from a table of crossing gains.
- [exp009](exp009_progress_reference.py) follows projected progress with zero schedule correction.
- [exp010](exp010_predictive_contour.py) computes body rates and collective against the next two aperture constraints on the whole-course reference.
- [exp012](exp012_vectorized_contour.py) batches the exp010 calculation for a latency comparison.

Stock VQ2 Practice batches on the 18.728 s reference counted every attempt, including resets. A clean lap requires 17 gate credits and zero contacts.

| Version and plan SHA prefix | Attempts | Powered | Clean | Best clean lap |
| --- | ---: | ---: | ---: | ---: |
| exp010, `cf4cc725` | 10 | 10 | 2 | 18.729 s |
| exp010, `1b8d1b07`, calibrated collective | 20 | 19 | 8 | 18.773 s |
| exp012, `1b8d1b07`, calibrated collective | 6 | 5 | 0 | — |
| exp010, `1b8d1b07`, paired IMU impulse filter | 8 | 7 | 3 | 18.756 s |
| exp010, `1b8d1b07`, extra gate-edge observations | 8 | 8 | 3 | 18.746 s |
| exp010, `1b8d1b07`, both sensor changes | 10 | 10 | 3 | 18.720 s |

On the 17.343 s planned course, exp010 recorded two clean finishes in ten powered starts. The fastest was **17.614 s**. [Frozen inputs and all ten results](../../experiments/exp010_vq2/README.md)
