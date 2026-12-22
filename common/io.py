"""Read complete JSON lines from a stream while its producer is still writing."""

import json
from enum import Enum, auto
from pathlib import Path


class ReaderPhase(Enum):
    WAITING_FOR_FILE = auto()
    TAILING = auto()
    CLOSED = auto()


class JsonLines:
    def __init__(self, path):
        self.path, self.stream = Path(path), None
        self.phase = ReaderPhase.WAITING_FOR_FILE

    def poll(self):
        return list(self._records())

    def _records(self):
        if self.phase is ReaderPhase.CLOSED:
            raise ValueError("record reader is closed")
        if self.phase is ReaderPhase.WAITING_FOR_FILE:
            try:
                self.stream = self.path.open()
            except FileNotFoundError:
                return
            self.phase = ReaderPhase.TAILING
        while True:
            position = self.stream.tell()
            line = self.stream.readline()
            if not line.endswith("\n"):
                self.stream.seek(position)
                return
            yield json.loads(line)

    def close(self):
        self.phase = ReaderPhase.CLOSED
        if self.stream is not None:
            self.stream.close()
