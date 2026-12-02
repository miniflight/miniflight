from target.aigp.controllers.classical.exp005_clocked_reference import Controller as ClockedCourse


class Controller(ClockedCourse):
    def phase_and_lag(self, stamp, position):
        return self.project(position, stamp - self.last_stamp), 0.
