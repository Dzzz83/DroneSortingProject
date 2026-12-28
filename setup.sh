#!/usr/bin/env bash
# Prepare the shared runtime. Unity installation/licensing stays with Unity Hub.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
fail() { echo "[FAIL] $*" >&2; exit 1; }
[[ "$(uname -s)" == Linux ]] || fail 'Use setup.ps1 on Windows.'
for tool in git docker; do
    command -v "$tool" >/dev/null || fail "Install $tool; see README."
done
git lfs version >/dev/null || fail 'Install Git LFS; see README.'
docker compose version >/dev/null || fail 'Install Docker Compose; see README.'
[[ "$(docker version --format '{{.Server.Os}}')" == linux ]] || fail 'Start Docker with Linux containers.'
editor="${UNITY_EDITOR:-$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity}"
[[ -x "$editor" ]] || fail 'Install Unity 6000.6.0f1 in Unity Hub, or set UNITY_EDITOR to its executable.'
git lfs install --local
git lfs pull --include='Unity/**,ROS1/package/models/**'
if git grep -I -l '^version https://git-lfs.github.com/spec/v1' -- Unity ROS1/package/models; then
    fail 'Git LFS assets are still pointers. Check LFS access and rerun setup.'
else
    result=$?
    [[ "$result" == 1 ]] || fail 'Could not inspect Git LFS assets.'
fi
docker compose build ros
docker compose run --rm --no-deps -T ros bash /repo/ROS1/docker/check_runtime.sh
echo '[OK] Runtime ready. Open Unity 6000.6.0f1 and follow README to run.'
