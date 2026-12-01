#!/usr/bin/env bash
# Run the RP1 motion or navigation simulation in Gazebo Harmonic.
set -euo pipefail

usage() {
    echo "Usage: $0 [--gui] [--motion RP1_REFERENCE.npz | --fast-lio | --scan | --web]"
    echo '       [--slam fast-lio|fast-livo2-livo] [--bind IPv4] [--port PORT]'
}
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
motion="$assets/motions/walk1_subject1.npz"
explicit_motion=false
localize=false
scan=false
web=false
slam=
bind=
port=
gui=()
arguments=("$@")
while (( $# )); do
    case "$1" in
        --gui) gui=(--gui) ;;
        --fast-lio) localize=true; slam=fast-lio ;;
        --scan) localize=true; scan=true ;;
        --web) localize=true; scan=true; web=true ;;
        --slam|--bind|--port)
            if (( $# < 2 )) || [[ -z "$2" ]]; then usage >&2; exit 2; fi
            case "$1" in
                --slam) slam="$2"; localize=true ;;
                --bind) bind="$2" ;;
                --port) port="$2" ;;
            esac
            shift
            ;;
        --motion)
            if (( $# < 2 )); then usage >&2; exit 2; fi
            motion="$2"
            explicit_motion=true
            shift
            ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

slam="${slam:-fast-lio}"
case "$slam" in
    fast-lio|fast-livo2-livo) ;;
    *) usage >&2; exit 2 ;;
esac
container=legbot-rp1-nav
network=(--network none)
if [[ "$web" == true ]]; then
    if [[ -z "$bind" ]]; then
        bind="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' || true)"
        bind="${bind:-127.0.0.1}"
    fi
    port="${port:-18772}"
    if [[ ! "$bind" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ || ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        echo 'Provide an IPv4 address and a port from 1 to 65535.' >&2
        exit 2
    fi
    container="legbot-rp1-web-$port"
    network=(--network bridge -p "$bind:$port:8765")
elif [[ -n "$bind" || -n "$port" ]]; then
    echo '--bind and --port require --web.' >&2
    exit 2
fi
container="${LEGBOT_RP1_CONTAINER:-$container}"

if [[ ! -s "$assets/rp1_mlp.yaml" || ! -d "$assets/python/onnxruntime" ||
      ! -s "$assets/robot/rp1.urdf" || ! -s "$assets/robot/rp1_28dof.xml" ]]; then
    echo 'RP1 assets are missing. Run tools/rp1/prepare.sh PARTY_MIMIC_CHECKOUT first.' >&2
    exit 1
fi
assets="$(realpath "$assets")"
if [[ "$localize" == true ]]; then
    if [[ "$explicit_motion" == true ]]; then usage >&2; exit 2; fi
    if [[ ! -f "$workspace/install/local_setup.bash" ||
          ( "$slam" == fast-lio && ! -x "$workspace/install/fast_lio/lib/fast_lio/fastlio_mapping" ) ||
          ( "$scan" == true && ! -x "$workspace/install/scan_planner/lib/scan_planner/scan_planner_node" ) ]]; then
        echo 'Build the Legbot Jazzy simulation workspace first.' >&2
        exit 1
    fi
    "$workspace/tools/rp1/prepare_velocity.sh"
    if [[ -z "${DISPLAY:-}" ]] && (( ! ${#gui[@]} )); then
        exec xvfb-run -a -s '-screen 0 1280x800x24' "$0" "${arguments[@]}"
    fi
    mounts=(--name "$container"
            -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_LOG_DIR=/logs
            -v "$workspace":/workspace/legbot:ro -v "$workspace/tools/g1":/g1:ro)
    if [[ "$slam" != fast-lio ]]; then
        livo="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
        if [[ ! -x "$livo/install/fast_livo2/lib/fast_livo2/fastlivo_mapping" ]]; then
            echo 'FAST-LIVO2 overlay is missing. Run tools/fastlivo2/build.sh first.' >&2
            exit 1
        fi
        mounts+=(-e LP_NUM_THREADS=4 -v "$(realpath "$livo")":/livo:ro)
    fi
else
    if [[ ! -s "$assets/rp1_mlp.onnx" || ! -s "$motion" ]]; then
        echo 'RP1 motion or PartyMimic ONNX is missing. Run tools/rp1/prepare.sh first.' >&2
        exit 1
    fi
    mounts=(-v "$(realpath "$motion")":/motion.npz:ro)
fi
graphics=()
if [[ "$localize" == true ]] || (( ${#gui[@]} )); then
    display="${DISPLAY:-}"
    if [[ ! "$display" =~ ^(unix:|:)([0-9]+)(\.[0-9]+)?$ ]] ||
            [[ ! -S "/tmp/.X11-unix/X${BASH_REMATCH[2]}" ]]; then
        echo 'Use --gui from an Ubuntu desktop terminal with a local X11 display.' >&2
        exit 1
    fi
    credentials="$(mktemp)"
    trap 'rm -f -- "$credentials"' EXIT
    xauth nlist "$display" | sed 's/^..../ffff/' | xauth -f "$credentials" nmerge -
    graphics=(-e DISPLAY="$display" -e XAUTHORITY=/tmp/rp1.Xauthority -e QT_X11_NO_MITSHM=1
              -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$credentials":/tmp/rp1.Xauthority:ro
              -e XDG_CACHE_HOME=/tmp/rp1-cache -e XDG_CONFIG_HOME=/tmp/rp1-config)
fi

mkdir -p "$workspace/log"
output="$(mktemp -d "$workspace/log/rp1-walk.XXXXXXXX")"
if [[ "$localize" == true && "$slam" != fast-lio ]]; then
    mkdir "$output/livo"
    mounts+=(-v "$output/livo":/livo/intel/src/pipelines/fast-livo2-demo/FAST-LIVO2/Log)
fi
echo "RP1 walking demo logs: $output"
if [[ "$web" == true ]]; then
    echo "RP1 Web console at http://$bind:$port/"
    echo "ROS launch log: $output/launch.log"
    exec > "$output/launch.log" 2>&1
fi
show_gui=false
if (( ${#gui[@]} )); then show_gui=true; fi
docker run --rm --init "${network[@]}" --user "$(id -u):$(id -g)" \
    -e GZ_IP=127.0.0.1 -e GZ_PARTITION="$container" "${graphics[@]}" \
    -v "$workspace/tools/rp1":/demo:ro -v "$assets":/rp1:ro "${mounts[@]}" \
    -v "$output":/logs "${LEGBOT_IMAGE:-legbot-jazzy-local:gui}" \
    bash -c 'set -e
             source /opt/ros/jazzy/setup.bash
             export PYTHONPATH="/rp1/python:/demo:${PYTHONPATH:-}"
             if [[ "$1" == true ]]; then
                 source /workspace/legbot/install/local_setup.bash
                 if [[ "$5" != fast-lio ]]; then source /livo/install/local_setup.bash; fi
                 exec ros2 launch /demo/navigation.launch.py scan:="$2" gui:="$3" web:="$4" slam:="$5"
             fi
             shift 5
             exec python3 /demo/simulation.py /rp1 /motion.npz /logs "$@"' \
    rp1 "$localize" "$scan" "$show_gui" "$web" "$slam" "${gui[@]}"
