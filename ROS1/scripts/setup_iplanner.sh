#!/usr/bin/env bash
# Download the published iPlanner checkpoint and export it for the depth-mapping node.
# Needs the detector environment from setup_demo.sh (it provides PyTorch).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(realpath "${PROJECT_ROOT:-$SCRIPT_DIR/../..}")"
source "$SCRIPT_DIR/internal/config.sh"
fail() { echo "[FAIL] $*" >&2; exit 1; }

MODEL_DIR="$PROJECT_ROOT/ROS1/models/iplanner"
CHECKPOINT="$MODEL_DIR/plannernet.pt"
ONNX="$MODEL_DIR/plannernet.onnx"
# Upstream link from https://github.com/leggedrobotics/iPlanner (README, "pre-trained network").
URL='https://drive.usercontent.google.com/download?id=1UD11sSlOZlZhzij2gG_OmxbBN4WxVsO_&export=download&confirm=t'

[[ -x "$DETECTOR_PYTHON" ]] || fail "Run bash ROS1/scripts/setup_demo.sh first (needs $DETECTOR_PYTHON)."
for tool in curl sha256sum; do command -v "$tool" >/dev/null || fail "Missing command: $tool"; done

if [[ ! -f "$CHECKPOINT" ]]; then
    echo '[1/3] Downloading the iPlanner checkpoint (about 213 MB).'
    curl -fL --retry 3 -o "$CHECKPOINT.part" "$URL"
    mv "$CHECKPOINT.part" "$CHECKPOINT"
fi
(cd "$MODEL_DIR" && sha256sum -c plannernet.sha256) || fail 'Checkpoint checksum mismatch; delete plannernet.pt and retry.'

echo '[2/3] Exporting ONNX with the detector environment.'
"$DETECTOR_PYTHON" "$SCRIPT_DIR/internal/iplanner_export.py" "$CHECKPOINT" "$ONNX"

echo '[3/3] Checking onnxruntime in the ROS environment.'
select_ros_environment
if ! "${ROS_RUNNER[@]}" -c '/usr/bin/python3 -c "import onnxruntime"' 2>/dev/null; then
    echo '[INFO] Install it inside the ROS environment, then retry the demo:'
    echo '       /usr/bin/python3 -m pip install --user onnxruntime==1.19.2'
fi
echo "[DONE] Set local_planner_backend: iplanner in ROS1/package/config/course_delivery_depth.yaml to use $ONNX."
