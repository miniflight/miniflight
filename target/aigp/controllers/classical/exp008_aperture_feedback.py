import numpy as np

from target.aigp.controllers.classical.exp007_axial_drag import Controller as AxialDrag


class _Controller(AxialDrag):
    def __init__(self, trajectory, config, rate_fit, estimate):
        super().__init__(trajectory, config, rate_fit, estimate)
