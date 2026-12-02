import numpy as np

from target.aigp.controllers.classical.exp007_axial_drag import Controller as AxialDrag


class _Controller(AxialDrag):
    def __init__(self, trajectory, config, rate_fit, estimate):
        super().__init__(trajectory, config, rate_fit, estimate)
        with np.load(trajectory, allow_pickle=False) as plan:
            self.gain_times = plan["feedback_time_s"]
            self.crossing_gains = plan["crossing_gains"]
            self.crossing_trim = plan["crossing_trim"]
            self.crossing_precision = plan["crossing_precision"]
