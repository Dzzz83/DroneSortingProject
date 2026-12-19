#!/usr/bin/env bash
# Train or evaluate without the Unity window. Close the editor on this project first.
#   headless.sh train RUN_ID CONFIG.yaml [mlagents-learn options]
#   headless.sh eval MODEL.onnx [evaluate.py options]
#   headless.sh check    (Unity and ROS trip memory agree)
# Set UNITY (editor executable) and VENV (Python environment) if yours differ.
set -euo pipefail
cd "$(dirname "$0")/../.."
UNITY="${UNITY:-D:/TeraBoxDownload/6000.6.0f1/Editor/Unity.exe}"
VENV="${VENV:-D:/year4/envs/ppo-rl}"
mode=$1; shift
export PYTHONIOENCODING=utf-8 PYTHONUNBUFFERED=1
if [ "$mode" = train ]; then
  id=$1 config=$2; shift 2
  "$VENV/Scripts/mlagents-learn.exe" "$config" --run-id="$id" --results-dir=Training/results --timeout-wait 600 "$@" &
elif [ "$mode" = check ]; then
  "$VENV/Scripts/python.exe" Training/ppo_avoidance/check_memory.py &
else
  "$VENV/Scripts/python.exe" Training/ppo_avoidance/evaluate.py "$@" &
fi
trainer=$!
"$UNITY" -batchmode -nographics -projectPath "$(pwd -W)/Unity" \
  -executeMethod DroneSorting.PPO.EditorTools.HeadlessTraining.Run \
  -logFile "$(pwd -W)/Training/results/unity_headless.log" &
unity=$!
trap 'kill $unity 2>/dev/null || true' EXIT  # stops only the Unity started here
while kill -0 $trainer 2>/dev/null; do
  if ! kill -0 $unity 2>/dev/null; then
    echo "Unity exited early; see Training/results/unity_headless.log"
    kill $trainer 2>/dev/null || true
    exit 1
  fi
  sleep 2
done
wait $trainer
