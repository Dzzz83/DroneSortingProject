#!/usr/bin/env bash
# Bounded, sequential custom Editor experiments. Stop only processes started here.
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$project_root"
trial_root="$project_root/ROS1/build/fixed-sensor-verification/20261206/${FRONT_MATRIX_NAME:-placement-matrix-2}"
if [[ -n "${FRONT_MATRIX_CASES:-}" && ! -r "$FRONT_MATRIX_CASES" ]]; then
    echo "Cannot read FRONT_MATRIX_CASES: $FRONT_MATRIX_CASES" >&2
    exit 1
fi
mkdir -p "$trial_root"
editor_pid=''
controller_pid=''
had_runner_failure=0
cleanup() {
    if [[ -n "$controller_pid" ]]; then kill "$controller_pid" 2>/dev/null || true; fi
    if [[ -n "$editor_pid" ]]; then kill "$editor_pid" 2>/dev/null || true; fi
    controller_pid=''
    editor_pid=''
}
trap cleanup EXIT
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM
# name layout scenario loaded fixed-head warehouse
while read -r name layout scenario loaded fixed_head warehouse memory; do
    [[ -n "$name" ]] || continue
    for value in "$loaded" "$fixed_head" "$warehouse" "${memory:-1}"; do
        if [[ "$value" != 0 && "$value" != 1 ]]; then
            echo "Case $name: loaded, fixed_head, warehouse and memory must be 0 or 1" >&2
            exit 1
        fi
    done
    output="$trial_root/$name"
    if [[ -e "$output" ]]; then echo "Refusing to overwrite $output"; exit 1; fi
    echo "START $name"
    controller_flags=()
    [[ "${memory:-1}" == 0 ]] || controller_flags+=(--static-memory)
    [[ "$fixed_head" == 0 ]] || controller_flags+=(--fixed-head)
    [[ "$warehouse" == 0 ]] || controller_flags+=(--warehouse --duration 540)
    # Background tools must not consume the case-list input.
    env FRONT_TRIAL_OUTPUT="$output" FRONT_TRIAL_LAYOUT="$layout" FRONT_TRIAL_SCENARIO="$scenario" \
        FRONT_TRIAL_LOADED="$loaded" FRONT_TRIAL_WAREHOUSE="$warehouse" \
        "$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity" -batchmode -projectPath "$project_root/Unity" \
        -executeMethod FrontNavigationTrial.Begin -logFile "$trial_root/$name-unity.log" </dev/null &
    editor_pid=$!
    distrobox enter ros-noetic -- bash -c '
        source /opt/ros/noetic/setup.bash
        source "$1/ROS1/build/linux-camera-workspace/devel/setup.bash"
        export PYTHONPATH="$1/ROS1/package/python:$1/ROS1/tools:$PYTHONPATH"
        cd "$1"
        shift
        exec /usr/bin/python3 ROS1/tools/run_front_navigation_trial.py "$@"
    ' bash "$project_root" --directory "$output" "${controller_flags[@]}" </dev/null &
    controller_pid=$!
    # A normal negative navigation outcome is recorded in summary.json. Process
    # failures still let later cases run, but must make the overall runner fail.
    wait "$controller_pid" || had_runner_failure=1
    controller_pid=''
    # The custom fixture owns completion and normally exits after its final action.
    wait "$editor_pid" || had_runner_failure=1
    editor_pid=''
    echo "END $name"
done < <(if [[ -n "${FRONT_MATRIX_CASES:-}" ]]; then cat "$FRONT_MATRIX_CASES"; else cat <<'CASES'
nose_barrier nose barrier 0 0 0
high_barrier high barrier 0 0 0
low_barrier low barrier 0 0 0
camera_barrier camera barrier 0 0 0
pair_barrier pair barrier 0 1 0
triple_barrier triple barrier 0 1 0
high_overhang high overhang 0 0 0
low_loaded_obstacle low low 1 0 0
high_warehouse high barrier 1 0 1
CASES
fi)
exit "$had_runner_failure"
