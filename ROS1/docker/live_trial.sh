#!/usr/bin/env bash
# One recorded loaded flight on Windows: ROS in Docker, Unity without its window.
# Close the editor on this project first.
#   ROS1/docker/live_trial.sh NAME [algorithm:=ppo speed:=0.4 ...]
# Results: ROS1/build/milestone2/NAME/{result.txt,physical.jsonl,ros.log,unity.log}
set -euo pipefail
cd "$(dirname "$0")/../.."
UNITY="${UNITY:-D:/TeraBoxDownload/6000.6.0f1/Editor/Unity.exe}"
name=$1; shift
root="$(pwd -W 2>/dev/null || pwd)"
out="$root/ROS1/build/milestone2/$name"
[ ! -e "$out/physical.jsonl" ] || { echo "Already recorded: $out" >&2; exit 1; }
mkdir -p "$out"
container="drone-ros-$name"
docker run -d --name "$container" -p 127.0.0.1:10000:10000 -p 127.0.0.1:10002:10002 \
  drone-sorting-ros roslaunch drone_sorting warehouse.launch "$@" >/dev/null
finish() { docker logs "$container" > "$out/ros.log" 2>&1 || true; docker rm -f "$container" >/dev/null; }
trap finish EXIT
# The recorder stops itself after 11 minutes; this only catches a Unity that never starts.
WAREHOUSE_VERIFY_OUTPUT="$out" timeout 900 "$UNITY" -batchmode -projectPath "$root/Unity" \
  -executeMethod WarehouseVerification.Begin -logFile "$out/unity.log" || true
cat "$out/result.txt" && echo
