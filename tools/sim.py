"""Process lifetime shared by native simulator adapters."""

import os
import signal
import subprocess


def stop_process(process):
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass  # The process group exited before the kill.
        process.wait(timeout=5)
