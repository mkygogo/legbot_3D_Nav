#!/usr/bin/env bash
# Launch the simulation with the browser as a goal input.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
gui=false
slam=fast-lio
positionals=()
for arg in "$@"; do
    case "$arg" in
        --gui) gui=true ;;
        --slam=fast-lio|--slam=fast-livo2-lio|--slam=fast-livo2-livo) slam="${arg#*=}" ;;
        -h|--help) echo "Usage: $0 [bind-address] [port] [--gui] [--slam=fast-lio|fast-livo2-lio|fast-livo2-livo]"; exit 0 ;;
        -*) echo "Unknown option: $arg" >&2; exit 2 ;;
        *) positionals+=("$arg") ;;
    esac
done
if (( ${#positionals[@]} > 2 )); then
    echo "Usage: $0 [bind-address] [port] [--gui]" >&2
    exit 2
fi
source tools/env.sh
if [[ "$slam" != fast-lio ]]; then
    if [[ -n "${LEGBOT_LIVO2_SETUP:-}" ]]; then
        source "$LEGBOT_LIVO2_SETUP"
    fi
    if ! ros2 pkg prefix fast_livo2 >/dev/null 2>&1; then
        echo 'FAST-LIVO2 overlay is unavailable. Build it with tools/fastlivo2/build.sh.' >&2
        exit 1
    fi
fi

bind="${positionals[0]:-127.0.0.1}"
port="${positionals[1]:-8765}"
mkdir -p "$PWD/log"
log_dir="$(mktemp -d "$PWD/log/web-simulation.XXXXXXXX")"
pids=()
cleanup() {
    for ((i=${#pids[@]}-1; i>=0; i--)); do
        kill -INT "${pids[i]}" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

start() {
    local name="$1"
    shift
    mkdir -p "$log_dir/$name"
    ROS_LOG_DIR="$log_dir/$name" env --default-signal=INT,QUIT \
        ros2 launch legbot_bringup "$@" > "$log_dir/$name.log" 2>&1 &
    pids+=("$!")
}

start web web_console.launch.py bind:="$bind" port:="$port" slam:="$slam"
start gazebo simulation.launch.py gui:="$gui" headless_rendering:=true enable_front_camera:=true
for attempt in {1..150}; do
    if grep -Fq 'Configured and activated rl_quadruped_controller' "$log_dir/gazebo.log"; then
        break
    fi
    if ! kill -0 "${pids[1]}" 2>/dev/null; then break; fi
    sleep 0.5
done
if ! grep -Fq 'Configured and activated rl_quadruped_controller' "$log_dir/gazebo.log"; then
    tail -n 30 "$log_dir/gazebo.log" >&2
    exit 1
fi

if [[ "$slam" == fast-lio ]]; then
    start stand go2_demo_control.launch.py crouch_wait_seconds:=5.0
    start fastlio fastlio.launch.py use_sim_time:=true \
        config:="$PWD/install/legbot_bringup/share/legbot_bringup/config/fastlio_sim.yaml"
else
    # Let the robot settle before FAST-LIVO2 estimates gravity and IMU bias.
    start stand go2_demo_control.launch.py crouch_wait_seconds:=5.0 localization_label:=FAST-LIVO2
    for attempt in {1..120}; do
        if grep -Fq 'Waiting for FAST-LIVO2 inputs:' "$log_dir/stand.log"; then break; fi
        if ! kill -0 "${pids[2]}" 2>/dev/null; then break; fi
        sleep 0.5
    done
    if ! grep -Fq 'Waiting for FAST-LIVO2 inputs:' "$log_dir/stand.log"; then
        tail -n 25 "$log_dir/stand.log" >&2
        exit 1
    fi
    vision=false
    if [[ "$slam" == fast-livo2-livo ]]; then vision=true; fi
    start fastlivo2 fastlivo2.launch.py vision:="$vision"
fi
start scan scan.launch.py use_sim_time:=true goal_slowdown_distance:=0.50
start waypoints scan_waypoints.launch.py output:="$log_dir/waypoints.json"
if [[ "$gui" == true ]]; then
    rviz_config="$log_dir/local-display.rviz"
    default_rviz_config="$PWD/install/legbot_bringup/share/legbot_bringup/rviz/scan_fastlio_flat.rviz"
    sed '/^Window Geometry:/,$d' "$default_rviz_config" > "$rviz_config"
    cat >> "$rviz_config" <<'RVIZ_GEOMETRY'
Window Geometry:
  Height: 700
  Width: 960
  X: 80
  Y: 45
RVIZ_GEOMETRY
    start rviz scan_rviz.launch.py config:="$rviz_config"
fi
printf 'Web console on http://%s:%s · logs in %s\n' "$bind" "$port" "$log_dir"
wait -n "${pids[@]}"
