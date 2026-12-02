from target.aigp.controllers.classical.exp005_clocked_reference import Controller as ClockedCourse


class Controller(ClockedCourse):
    def phase_and_lag(self, stamp, position):
        scheduled, _ = super().phase_and_lag(stamp, position)
        phase = self.project(position, stamp - self.last_stamp)
        return phase, scheduled - phase
