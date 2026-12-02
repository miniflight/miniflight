# Exp010 on stock VQ2

The [Python controller](../../controllers/classical/exp010_predictive_contour.py) flew a 17.343 s planned trajectory in Track Practice. Two of ten powered starts finished all 17 gates with zero contacts, in 17.614 s and 17.849 s. [All ten starts](starts.jsonl)

The `inputs/` directory contains the exact map, racing line, pose trajectory and body-rate calibration from those starts. Git LFS stores the files. The NPZ files contain NumPy arrays and load with `allow_pickle=False`.

The runner supplies an `estimate` function returning device time in seconds, NED position in metres, NED velocity in metres per second and body roll, pitch and yaw in radians.

From the repository root, load the frozen calibration.
```python
import json
from pathlib import Path
import numpy as np
from miniflight.position import PositionConfig
from target.aigp.controllers import load_controller

data = Path("target/aigp/experiments/exp010_vq2/inputs")
rates = json.loads((data / "rate-fit.json").read_text())["axes"]
with np.load(data / "plan.npz", allow_pickle=False) as plan:
    config = PositionConfig(**json.loads(str(plan["config"])))
controller = load_controller("exp010_predictive_contour")(data / "plan.npz", config, rates, estimate)
```
