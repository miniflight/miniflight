import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from target.aigp.controllers import BaseController, load_controller


class ControllerSelectionTest(unittest.TestCase):
    def test_external_controller(self):
        module = SimpleNamespace(Controller=BaseController)
        with patch.dict(sys.modules, {"research.pilot": module}):
            self.assertIs(load_controller("research.pilot"), BaseController)
