"""Where the MNIST dataset lives: outside OneDrive so 64 MB of downloads are not synced.

SNN_DATA_DIR overrides it; the default is ~/snn_data (torchvision creates MNIST/raw inside).
"""

import os
from pathlib import Path

DATA_DIR = Path(os.environ.get("SNN_DATA_DIR", Path.home() / "snn_data"))
MNIST_RAW = DATA_DIR / "MNIST" / "raw"
