# Classical racing experiments

Install Miniflight with its AIGP dependencies and put this checkout on the Python path.
An experiment supplies its own estimator and any inputs its controller needs.
See the [exp010 replay inputs](exp010_vq2/README.md) for its constructor.

- [exp005](miniflight_racing/exp005_clocked_reference.py) follows a timed position and attitude trajectory.
- [exp006](miniflight_racing/exp006_contour_clock.py) projects the estimated position onto the path and tracks schedule lag.
- [exp007](miniflight_racing/exp007_axial_drag.py) includes drag along the body thrust axis.
- [exp008](miniflight_racing/exp008_aperture_feedback.py) applies bounded feedback from a table of crossing gains.
- [exp009](miniflight_racing/exp009_progress_reference.py) follows projected progress with zero schedule correction.
- [exp010](miniflight_racing/exp010_predictive_contour.py) computes body rates and collective against the next two aperture constraints on the whole-course reference.
- [exp012](miniflight_racing/exp012_vectorized_contour.py) batches the exp010 calculation for a latency comparison.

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
