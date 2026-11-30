#!/usr/bin/env bash
# Run the pinned G1 walking example in the Legbot Gazebo Jazzy image.
set -euo pipefail

usage() { echo "Usage: $0 [--gui] [--fast-lio | --scan | --web] [--building] [--slam fast-lio|fast-livo2-lio|fast-livo2-livo] [--bind IPv4] [--port PORT]"; }
gui=false
localize=false
scan=false
web=false
world=flat
slam=
bind=
port=
while (( $# )); do
    case "$1" in
        --gui) gui=true ;;
        --fast-lio) localize=true; slam=fast-lio ;;
        --scan) scan=true; localize=true ;;
        --web) web=true; scan=true; localize=true ;;
        --building) world=building; localize=true ;;
        --bind|--port|--slam)
            if (( $# < 2 )) || [[ -z "$2" ]]; then usage >&2; exit 2; fi
            case "$1" in
                --bind) bind="$2" ;;
                --port) port="$2" ;;
                --slam) slam="$2"; localize=true ;;
            esac
            shift
            ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done
if [[ -z "$slam" ]]; then
    if [[ "$web" == true ]]; then slam=fast-livo2-livo; else slam=fast-lio; fi
fi
case "$slam" in
    fast-lio|fast-livo2-lio|fast-livo2-livo) ;;
    *) usage >&2; exit 2 ;;
esac

network=(--network none)
if [[ "$web" == true ]]; then
    if [[ -z "$bind" ]]; then
        bind="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' || true)"
        bind="${bind:-127.0.0.1}"
    fi
    port="${port:-18770}"
    if [[ ! "$bind" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ||
          ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        echo 'Provide an IPv4 address and a port from 1 to 65535.' >&2
        exit 2
    fi
    network=(--network bridge -p "$bind:$port:8765")
elif [[ -n "$bind" || -n "$port" ]]; then
    echo '--bind and --port require --web.' >&2
    exit 2
fi

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
image="${LEGBOT_IMAGE:-legbot-jazzy-local:gui}"
container="${LEGBOT_G1_CONTAINER:-legbot-g1-walk}"
upstream="$workspace/.deps/g1-diego"
revision=86aee0096334f8694683b2cf73b17ebd1901243a
onnx="$workspace/third_party/onnxruntime"
docker image inspect "$image" >/dev/null
test -r "$onnx/include/onnxruntime_cxx_api.h" && test -r "$onnx/lib/libonnxruntime.so" || {
    echo "Missing the Legbot ONNX Runtime dependency under $onnx." >&2
    exit 1
}

graphics=()
if [[ "$gui" == true ]]; then
    display="${DISPLAY:-}"
    if [[ ! "$display" =~ ^(unix:|:)([0-9]+)(\.[0-9]+)?$ ]] ||
            [[ ! -S "/tmp/.X11-unix/X${BASH_REMATCH[2]}" ]]; then
        echo 'Use --gui from an Ubuntu desktop terminal with a local X11 display.' >&2
        exit 1
    fi
    credentials="$(mktemp)"
    trap 'rm -f -- "$credentials"' EXIT
    xauth nlist "$display" | sed 's/^..../ffff/' | xauth -f "$credentials" nmerge -
    graphics=(-e DISPLAY="$display" -e XAUTHORITY=/tmp/g1.Xauthority -e QT_X11_NO_MITSHM=1
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$credentials":/tmp/g1.Xauthority:ro
        -e XDG_CACHE_HOME=/tmp/g1-cache -e XDG_CONFIG_HOME=/tmp/g1-config)
fi

localization=()
if [[ "$localize" == true ]]; then
    if [[ ! -f "$workspace/install/local_setup.bash" ||
          ( "$slam" == fast-lio && ! -x "$workspace/install/fast_lio/lib/fast_lio/fastlio_mapping" ) ]]; then
        echo 'Build the Legbot simulation workspace before starting localization.' >&2
        exit 1
    fi
    localization=(-v "$workspace":/workspace/legbot:ro)
    if [[ "$slam" != fast-lio ]]; then
        directory="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
        if [[ ! -x "$directory/install/fast_livo2/lib/fast_livo2/fastlivo_mapping" ]]; then
            echo "FAST-LIVO2 overlay is missing under $directory. Run tools/fastlivo2/build.sh first." >&2
            exit 1
        fi
        localization+=(-v "$directory":/livo)
    fi
    if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
        graphics+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display)
        egl_vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
        if [[ -r "$egl_vendor" ]]; then
            graphics+=(-v "$egl_vendor":/tmp/legbot-egl.json:ro
                -e __EGL_VENDOR_LIBRARY_FILENAMES=/tmp/legbot-egl.json)
        fi
    fi
fi

if [[ ! -d "$upstream/.git" ]]; then
    git init -q "$upstream"
    git -C "$upstream" remote add origin https://github.com/RoboticsLabURJC/2025-tfg-diego-lopez.git
fi
if ! git -C "$upstream" cat-file -e "$revision^{commit}" 2>/dev/null; then
    git -C "$upstream" fetch --depth 1 origin "$revision"
fi
if [[ "$(git -C "$upstream" rev-parse HEAD 2>/dev/null || true)" != "$revision" ]]; then
    git -C "$upstream" checkout --detach "$revision"
fi
if [[ ! -x "$upstream/install/g1_locomotion/lib/g1_locomotion/policy_manager_main" ||
      ! -f "$upstream/install/g1_sim/share/g1_sim/models/g1_29dof_training_pd/model.sdf" ]]; then
    docker run --rm --network none --user "$(id -u):$(id -g)" -w /g1 \
        -v "$upstream":/g1 -v "$onnx/include":/usr/local/include:ro \
        -v "$(realpath "$onnx/lib/libonnxruntime.so")":/usr/local/lib/libonnxruntime.so:ro \
        "$image" bash -c '
            set -eo pipefail
            source /opt/ros/jazzy/setup.bash
            export MAKEFLAGS=-j2
            colcon build --executor sequential --base-paths g1_locomotion g1_sim \
                --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
        '
fi

mkdir -p "$workspace/log"
log_dir="$(mktemp -d "$workspace/log/g1-walk.XXXXXXXX")"
echo "G1 walking demo logs: $log_dir"
if [[ "$web" == true ]]; then echo "G1 web console at http://$bind:$port/"; fi
docker run --rm --init -i "${network[@]}" --name "$container" --user "$(id -u):$(id -g)" \
    "${graphics[@]}" "${localization[@]}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_IP=127.0.0.1 \
    -e GZ_PARTITION="$container" -e ROS_LOG_DIR=/logs -e LD_LIBRARY_PATH=/onnx \
    -v "$upstream":/g1:ro -v "$onnx/lib":/onnx:ro -v "$log_dir":/logs \
    -v "$workspace/tools/g1":/demo:ro "$image" bash -s -- "$gui" "$localize" "$scan" "$world" "$web" "$slam" <<'CONTAINER'
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /g1/install/local_setup.bash
if [[ "$2" == true ]]; then
    source /workspace/legbot/install/local_setup.bash
    if [[ "$6" != fast-lio ]]; then source /livo/install/local_setup.bash; fi
fi
pids=()
cleanup() {
    if (( ${#pids[@]} )); then
        kill -INT "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# Start the controller before Gazebo's delayed robot spawn.
policy_args=()
if [[ "$4" == building ]]; then
    policy_args=(--ros-args -r /g1/pelvis/odometry:=/g1/pelvis/policy_odometry)
fi
env --default-signal=INT,QUIT /g1/install/g1_locomotion/lib/g1_locomotion/policy_manager_main \
    "${policy_args[@]}" > /logs/policy.log 2>&1 &
pids+=("$!")
check_args=()
if [[ "$2" == true ]]; then
    check_args=(--slam "$6")
    env --default-signal=INT,QUIT ros2 launch /demo/fastlio_sim.launch.py \
        gui:="$1" scan:="$3" world:="$4" web:="$5" slam:="$6" > /logs/gazebo.log 2>&1 &
else
    env --default-signal=INT,QUIT ros2 launch /g1/install/g1_sim/share/g1_sim/g1_sim/sim_core.py \
        robot_model:=g1_training_pd gui:="$1" use_software_rendering:="$1" > /logs/gazebo.log 2>&1 &
fi
pids+=("$!")
if [[ "$3" == true && ( "$1" == true || "$5" == true ) ]]; then
    if [[ "$1" == true ]]; then
        echo 'In RViz, choose 2D Goal Pose and click a nearby point once the point cloud appears.'
    fi
    wait -n "${pids[@]}"
    exit
fi

check_script=/demo/walk_check.py
if [[ "$3" == true ]]; then
    check_script=/demo/scan_check.py
    check_args=()
fi
if ! /usr/bin/python3 "$check_script" "${check_args[@]}"; then
    tail -n 20 /logs/policy.log /logs/gazebo.log >&2
    exit 1
fi
if [[ "$1" == true ]]; then
    echo 'Demo complete. Press Ctrl+C to close the simulation.'
    wait -n "${pids[@]}"
fi
CONTAINER
