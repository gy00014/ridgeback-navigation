#!/usr/bin/env bash
# Run one independent Nav2 validation suite against the garage.
set -e
if [[ $# -ne 3 ]]; then
    printf 'Usage: bash %s CALIBRATION_JSON TRIALS_JSON OUTPUT_DIR\n' "$0" >&2
    exit 2
fi
calibration=$(realpath -e "$1")
trials=$(realpath -e "$2")
output=$(realpath -m "$3")
workspace=$(cd "$(dirname "$0")/.." && pwd)
isaac_root=${ISAAC_ROOT:-"$HOME/isaacsim"}
cd "$workspace"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
mkdir -p "$output"
fixture=()
if [[ ${R01_OBSTACLE:-false} == true ]]; then
    fixture=(--validation-box 2.1 -4.0)
fi
scan=()
if [[ ${R01_LOCALIZATION_SCAN:-${R01_PRECISION:-false}} == true ]]; then
    scan=(--localization-scan)
fi

sim_group=''
nav_group=''
pitch_group=''
cleanup() {
    if [[ -n $pitch_group ]]; then
        kill -TERM -- "-$pitch_group" 2>/dev/null || true
    fi
    if [[ -n $nav_group ]]; then
        kill -TERM -- "-$nav_group" 2>/dev/null || true
    fi
    if [[ -n $sim_group ]]; then
        kill -TERM -- "-$sim_group" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

wait_for_log() {
    local pid=$1 logfile=$2 pattern=$3
    for ((attempt=0; attempt<40; attempt++)); do
        if grep -q "$pattern" "$logfile"; then
            return
        fi
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 1
    done
    printf 'Startup failed: %s\n' "$logfile" >&2
    tail -25 "$logfile" >&2
    return 1
}

setsid env -u PYTHONPATH \
    LD_LIBRARY_PATH="$isaac_root/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    "$isaac_root/python.sh" -u tools/ridgeback_drive_sim.py --headless \
    --environment environment_setting.usd --spawn 0 -4 0 --contact-metrics \
    --export-map "$output/map.yaml" --map-resolution "${R01_MAP_RESOLUTION:-0.05}" \
    --calibration "$calibration" "${fixture[@]}" "${scan[@]}" > "$output/sim.log" 2>&1 &
sim_group=$!
wait_for_log "$sim_group" "$output/sim.log" '^READY'
setsid ros2 run ridgeback_navigation pitch_monitor_node --ros-args -p use_sim_time:=true \
    > "$output/pitch_monitor.log" 2>&1 &
pitch_group=$!
setsid ros2 launch ridgeback_navigation r01_validation.launch.py "map:=$output/map.yaml" \
    "precision:=${R01_PRECISION:-false}" \
    "scan_refine:=${R01_SCAN_REFINE:-false}" \
    > "$output/nav.log" 2>&1 &
nav_group=$!
wait_for_log "$nav_group" "$output/nav.log" 'Managed nodes are active'
python3 -u tools/r01_nav_trials.py "$trials" "$output" --timeout "${R01_TRIAL_TIMEOUT:-35}" \
    --check-spawn 0 -4 0
