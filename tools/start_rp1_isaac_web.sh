#!/usr/bin/env bash
# Start the RP1 Isaac Sim warehouse and the ROS 2 browser navigation stack.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
bind=127.0.0.1
port=18780
navigation_domain="${RP1_ISAAC_ROS_DOMAIN_ID:-96}"
isaac="${ISAAC_SIM_PATH:-$HOME/unitree/shenlan_rl/isaacsim}"
description="${LEGBOT_RP1_DESCRIPTION:-$HOME/roboparty/jr_rp1_urdf}"
image="${LEGBOT_IMAGE:-legbot-jazzy-local:gui}"
scene=warehouse
slam=fast-lio
max_speed=0.35
headless=false
sim_options=()
usage() {
    echo "Usage: $0 [--bind IPv4] [--port PORT] [--headless] [--scene warehouse|room|cylinders|terrain|USD] [--slam fast-lio|fast-livo2-livo] [--spawn X Y] [--max-speed MPS] [--motion-bvh]"
    echo "Environment: ISAAC_SIM_PATH, LEGBOT_RP1_DESCRIPTION, LEGBOT_IMAGE, LEGBOT_LIVO2_DIR, RP1_ISAAC_ROS_DOMAIN_ID"
}
while (( $# )); do
    case "$1" in
        --bind|--port|--scene|--max-speed|--slam)
            if (( $# < 2 )) || [[ -z "$2" ]]; then usage >&2; exit 2; fi
            case "$1" in
                --bind) bind="$2" ;;
                --port) port="$2" ;;
                --scene) scene="$2" ;;
                --slam) slam="$2" ;;
                --max-speed) max_speed="$2" ;;
            esac
            shift ;;
        --headless) headless=true; sim_options+=(--headless) ;;
        --motion-bvh) sim_options+=(--motion-bvh) ;;
        --spawn)
            if (( $# < 3 )); then usage >&2; exit 2; fi
            sim_options+=(--spawn "$2" "$3")
            shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done
slam_mounts=()
case "$slam" in
    fast-lio) ;;
    fast-livo2-livo)
        livo="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
        if [[ ! -f "$livo/install/.legbot-rp1-mid360" ||
              ! -x "$livo/install/fast_livo2/lib/fast_livo2/fastlivo_mapping" ]]; then
            echo "Build the RP1 FAST-LIVO2 overlay with $workspace/tools/fastlivo2/build.sh first." >&2
            exit 1
        fi
        slam_mounts+=(-v "$(realpath "$livo"):/livo:ro")
        sim_options+=(--sync-livo-sensors)
        ;;
    *) usage >&2; exit 2 ;;
esac
if [[ ! "$bind" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ || ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
    echo 'Provide an IPv4 address and a port from 1 to 65535.' >&2
    exit 2
fi
if [[ ! "$navigation_domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( navigation_domain > 232 )); then
    echo 'RP1_ISAAC_ROS_DOMAIN_ID must be an integer from 0 to 232.' >&2
    exit 2
fi
if [[ ! -x "$isaac/python.sh" || ! -s "$description/urdf/rp1_24dof.urdf" ]]; then
    echo 'Set ISAAC_SIM_PATH and LEGBOT_RP1_DESCRIPTION to the Isaac Sim 5.1 and RP1 URDF directories.' >&2
    exit 1
fi
if [[ ! -x "$workspace/install/fast_lio/lib/fast_lio/fastlio_mapping" ||
      ! -x "$workspace/install/scan_planner/lib/scan_planner/scan_planner_node" ]]; then
    echo 'Build the Legbot Jazzy navigation workspace first.' >&2
    exit 1
fi
if [[ "$headless" != true ]]; then
    if [[ -z "${DISPLAY:-}" && -S /tmp/.X11-unix/X0 ]]; then export DISPLAY=:0; fi
    if [[ -z "${DISPLAY:-}" ]]; then
        echo 'Launch from the Isaac workstation desktop to open its simulation window.' >&2
        exit 1
    fi
fi

mkdir -p "$workspace/log"
exec {launch_lock}>"$workspace/log/rp1-isaac-web-domain-$navigation_domain.lock"
if ! flock -n "$launch_lock"; then
    echo "RP1 Isaac Web is already running on ROS domain $navigation_domain." >&2
    exit 1
fi
output="$(mktemp -d "$workspace/log/rp1-isaac-web.XXXXXXXX")"
container="rp1-isaac-web-$navigation_domain-$$"
sim_pid=
ros_pid=
cleanup() {
    trap - EXIT INT TERM
    if [[ -n "$sim_pid" ]]; then kill -TERM -- "-$sim_pid" 2>/dev/null || true; fi
    docker stop -t 2 "$container" >/dev/null 2>&1 || true
    if [[ -n "$ros_pid" ]]; then kill "$ros_pid" 2>/dev/null || true; fi
    if [[ -n "$sim_pid" ]] && kill -0 -- "-$sim_pid" 2>/dev/null; then
        kill -KILL -- "-$sim_pid" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

export ROS_DOMAIN_ID="$navigation_domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
docker run --rm --init --pull never --name "$container" --network host --ipc host --pid host \
    --user "$(id -u):$(id -g)" \
    -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE -e FASTDDS_BUILTIN_TRANSPORTS -e ROS_LOG_DIR=/logs \
    -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 \
    -v "$workspace:/workspace/legbot:ro" -v "$output:/logs" \
    -v "$(realpath "$description"):/rp1-description:ro" "${slam_mounts[@]}" -w /workspace/legbot \
    "$image" bash -c '
        source tools/env.sh || exit
        if [[ "$5" == fast-livo2-livo ]]; then source /livo/install/local_setup.bash || exit; fi
        export PYTHONPATH="/workspace/legbot/tools/rp1${PYTHONPATH:+:$PYTHONPATH}"
        exec ros2 launch /workspace/legbot/tools/rp1/isaac_navigation.launch.py bind:="$1" port:="$2" max_speed:="$3" scene:="$4" slam:="$5"
    ' rp1 "$bind" "$port" "$max_speed" "$scene" "$slam" {launch_lock}>&- >"$output/navigation.log" 2>&1 &
ros_pid=$!
ISAAC_SIM_PATH="$isaac" setsid "$workspace/tools/start_rp1_isaac.sh" --navigation --camera \
    --scene "$scene" --urdf "$description/urdf/rp1_24dof.urdf" "${sim_options[@]}" {launch_lock}>&- >"$output/isaac.log" 2>&1 &
sim_pid=$!

echo "RP1 browser console: http://$bind:$port/"
echo "Wait for the map and pose before selecting a goal. Logs: $output"
if wait -n "$ros_pid" "$sim_pid"; then
    exit 0
else
    status=$?
    echo "An RP1 process exited. See $output/isaac.log and $output/navigation.log" >&2
    exit "$status"
fi
