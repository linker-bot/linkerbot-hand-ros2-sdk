"""Tests use a dedicated localhost ROS domain and never open device transports."""

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

os.environ.setdefault("ROS_DOMAIN_ID", "219")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
