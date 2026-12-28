#!/usr/bin/env bash
# Train or evaluate without the Unity window. Close the editor on this project first.
#   headless.sh train RUN_ID CONFIG.yaml [mlagents-learn options]
#   headless.sh eval MODEL.onnx [evaluate.py options]
#   headless.sh check    (Unity and ROS trip memory agree)
# Set UNITY (editor executable) and VENV (Python environment) in Git Bash.
set -euo pipefail
cd "$(dirname "$0")/../.."
: "${UNITY:?Set UNITY to the Unity Editor executable}"
: "${VENV:?Set VENV to the Windows ML-Agents environment}"
mode=$1; shift
case "$mode" in
  train|eval|check) ;;
  *) echo "Expected train, eval or check" >&2; exit 1 ;;
esac
mkdir -p Training/results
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
# Unity connects once, when Play starts, so the trainer must already be listening.
until netstat -an | grep -Eq "[:.]5004 .*LISTEN"; do
  kill -0 $trainer 2>/dev/null || { echo "The trainer stopped before Unity started" >&2; exit 1; }
  sleep 1
done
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
