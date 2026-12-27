#!/usr/bin/env bash
# Check the built image without starting a ROS graph or moving the drone.
set -euo pipefail
python3 - <<'PY'
from pathlib import Path
import platform
import sys
import xml.etree.ElementTree as ET

import aiohttp
import numpy
import onnxruntime
import rospy
import rospkg
from drone_sorting.dashboard.telemetry import load_course

assert sys.version_info[:2] == (3, 8), "Runtime requires Noetic Python 3.8"
assert platform.machine() == "x86_64", "Runtime requires Linux x86-64"
root = Path(rospkg.RosPack().get_path("drone_sorting"))
load_course(root / "config/course_maps/two_warehouse.json")
for name in ("ppo_traffic.onnx", "ppo_history_step.onnx", "ppo_history_head.onnx"):
    path = root / "models" / name
    with path.open("rb") as model:
        assert not model.read(43).startswith(b"version https://git-lfs.github.com/spec/v1"), path
    onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
for name in ("warehouse.launch", "dashboard.launch", "unity_endpoint.launch"):
    ET.parse(root / "launch" / name)
assert (root / "web/dashboard/workspace.html").is_file()
print("Runtime check passed: ROS, NumPy, dashboard, course map and PPO and transformer models")
PY
