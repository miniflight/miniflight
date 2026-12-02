# Classical racing experiments

Give each experiment a filename such as `exp010_predictive_contour.py`. Export `Controller` from its first commit. Keep a flown version available for comparison when testing a different control law.

Run `python -m target.aigp.simulator --list-controllers` to see the modules. The picker accepts the filename without `.py`, such as `exp010_predictive_contour`. Use the grouped name if two files share a name.

The clocked experiments take a trajectory, a vehicle configuration, a body-rate calibration and a function that supplies the current pose and velocity. Stock Practice supplies those inputs when it constructs a controller for a lap.
