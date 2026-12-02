import unittest
from target.aigp.controllers import get_available_controllers, load_controller


class ControllerSelectionTest(unittest.TestCase):
    def test_grouped_experiment_by_filename(self):
        module = "classical.exp010_predictive_contour"
        self.assertIn(module, get_available_controllers())
        self.assertIs(load_controller(module), load_controller("exp010_predictive_contour"))
