#!/usr/bin/env bash
# Start the isolated ROS 2 MuJoCo test for RP1.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
cache="$workspace/.deps/rp1-mujoco"
container="${LEGBOT_RP1_MUJOCO_CONTAINER:-legbot-rp1-mujoco}"
scene=
lidar=
slam=fast-lio
localize=false
scan=false
web=false
gui=false
gpu=false
cpus=
max_speed=
bind=
port=
usage() { echo "Usage: $0 [--terrain | --cylinders | --room] [--gui [--gpu]] [--cpus N] [--fast-lio | --scan | --web [--bind IPv4] [--port PORT]] [--slam fast-lio|fast-livo2-livo] [--lidar ideal|mid360] [--max-speed MPS]"; }
while (( $# )); do
    case "$1" in
        --terrain|--cylinders|--room)
            if [[ -n "$scene" && "$scene" != "${1#--}" ]]; then usage >&2; exit 2; fi
            scene="${1#--}"
            ;;
        --fast-lio) localize=true ;;
        --scan) localize=true; scan=true ;;
        --web) localize=true; scan=true; web=true ;;
        --gui) gui=true ;;
        --gpu) gpu=true ;;
        --bind|--port|--cpus|--lidar|--max-speed|--slam)
            if (( $# < 2 )) || [[ -z "$2" ]]; then usage >&2; exit 2; fi
            case "$1" in
                --bind) bind="$2" ;;
                --port) port="$2" ;;
                --cpus) cpus="$2" ;;
                --lidar) lidar="$2" ;;
                --slam) slam="$2" ;;
                --max-speed) max_speed="$2" ;;
            esac
            shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

case "$slam" in
    fast-lio) lidar="${lidar:-ideal}" ;;
    fast-livo2-livo)
        localize=true
        lidar="${lidar:-mid360}"
        if [[ "$lidar" != mid360 ]]; then
            echo 'RP1 MuJoCo FAST-LIVO2 requires --lidar mid360.' >&2
            exit 2
        fi
        ;;
    *) usage >&2; exit 2 ;;
esac

if [[ -n "$max_speed" && "$scan" != true ]]; then
    echo '--max-speed requires --scan or --web.' >&2
    exit 2
fi

case "$lidar" in
    ideal) ;;
    mid360)
        if [[ "$localize" != true ]]; then
            echo '--lidar mid360 requires --fast-lio, --scan or --web.' >&2
            exit 2
        fi
        ;;
    *) usage >&2; exit 2 ;;
esac

if [[ "$gpu" == true && "$gui" != true ]]; then
    echo '--gpu requires --gui.' >&2
    exit 2
fi
if [[ -z "$cpus" ]]; then
    if [[ "$gui" == true ]]; then cpus=3; else cpus=2; fi
fi
if [[ ! "$cpus" =~ ^[1-9][0-9]*$ ]]; then
    echo '--cpus requires a positive whole number.' >&2
    exit 2
fi

gpu_options=(-e NVIDIA_VISIBLE_DEVICES=void)
graphics=(-e MUJOCO_GL=disable)
if [[ ( "$web" == true || "$slam" == fast-livo2-livo ) && "$gui" != true ]]; then
    graphics=(-e MUJOCO_GL=egl -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=1)
fi
if [[ "$gui" == true ]]; then
    display="${DISPLAY:-}"
    if [[ ! "$display" =~ ^(unix:|:)([0-9]+)(\.[0-9]+)?$ ]] ||
            [[ ! -S "/tmp/.X11-unix/X${BASH_REMATCH[2]}" ]]; then
        echo 'Use --gui from an Ubuntu desktop terminal with a local X11 or XWayland display.' >&2
        exit 1
    fi
    if ! command -v xauth >/dev/null; then
        echo 'Install xauth on the host to use --gui.' >&2
        exit 1
    fi
    credentials="$(mktemp)"
    trap 'rm -f -- "$credentials"' EXIT
    xauth nlist "$display" | sed 's/^..../ffff/' | xauth -f "$credentials" nmerge -
    graphics=(-e MUJOCO_GL=glfw
              -e DISPLAY="$display" -e XAUTHORITY=/tmp/rp1.Xauthority
              -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$credentials":/tmp/rp1.Xauthority:ro)
    if [[ "$gpu" == true ]]; then
        gpu_options=(--runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=graphics,display
                     -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
    else
        graphics+=(-e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=1)
    fi
fi

network=(--network none)
if [[ "$web" == true ]]; then
    if [[ -z "$bind" ]]; then
        bind="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' || true)"
        bind="${bind:-127.0.0.1}"
    fi
    port="${port:-18777}"
    if [[ ! "$bind" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ || ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        echo 'Provide an IPv4 address and a port from 1 to 65535.' >&2
        exit 2
    fi
    network=(--network bridge -p "$bind:$port:8765")
elif [[ -n "$bind" || -n "$port" ]]; then
    echo '--bind and --port require --web.' >&2
    exit 2
fi
mounts=()
if [[ "$localize" == true ]]; then
    if [[ ! -f "$workspace/install/local_setup.bash" ||
          ! -x "$workspace/install/fast_lio/lib/fast_lio/fastlio_mapping" ||
          ( "$scan" == true && ! -x "$workspace/install/scan_planner/lib/scan_planner/scan_planner_node" ) ]]; then
        echo 'Build the Legbot Jazzy simulation workspace first.' >&2
        exit 1
    fi
    mkdir -p "$workspace/log"
    output="$(mktemp -d "$workspace/log/rp1-mujoco.XXXXXXXX")"
    mounts=(-v "$workspace":/workspace/legbot:ro -v "$output":/logs -e ROS_LOG_DIR=/logs)
    echo "RP1 MuJoCo logs: $output"
fi
if [[ "$slam" == fast-livo2-livo ]]; then
    livo="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
    if [[ ! -f "$livo/install/.legbot-rp1-mid360" ||
          ! -x "$livo/install/fast_livo2/lib/fast_livo2/fastlivo_mapping" ]]; then
        echo 'Build the FAST-LIVO2 MID-360 overlay with tools/fastlivo2/build.sh first.' >&2
        exit 1
    fi
    mounts+=(-v "$(realpath "$livo")":/livo:ro)
fi
if [[ ! -s "$assets/rp1_mlp.yaml" || ! -d "$assets/python/onnxruntime" ]]; then
    echo 'Prepare the RP1 assets using tools/rp1/prepare.sh PARTY_MIMIC_CHECKOUT first.' >&2
    exit 1
fi
"$workspace/tools/rp1/prepare_velocity.sh"

mkdir -p "$cache/python"
if [[ "$lidar" == mid360 ]]; then
    table="$cache/mid360.npy"
    table_checksum=9fa0165576f0060488254f04bd647a891004d4f4faa6e9b03b69d830c117c9a3
    if [[ ! -f "$table" ]] || ! sha256sum --check --status <<<"$table_checksum  $table"; then
        table_revision=e6b879df4b96daaed30ef10fe02650d29048fa9b
        table_url="https://raw.githubusercontent.com/TATP-233/MuJoCo-LiDAR/$table_revision/src/mujoco_lidar/scan_mode/mid360.npy"
        partial="$table.part.$$"
        curl -fsSL --retry 3 -o "$partial" "$table_url"
        sha256sum --check <<<"$table_checksum  $partial"
        mv -- "$partial" "$table"
    fi
fi
description="${LEGBOT_RP1_DESCRIPTION:-}"
if [[ -z "$description" ]]; then
    revision=0d249deceadf38a0cd36cd6f9cda7ede4c29688f
    description="$cache/jr_rp1_urdf/$revision"
    if [[ ! -s "$description/mjcf/robot_24dof.xml" ]]; then
        (
            mkdir -p -- "$(dirname -- "$description")"
            checkout="$(mktemp -d "${description}.XXXXXXXX")"
            trap 'rm -rf -- "$checkout"' EXIT
            git -C "$checkout" init --quiet
            git -C "$checkout" fetch --quiet --depth 1 git@github.com:mkygogo/jr_rp1_urdf.git "$revision"
            git -C "$checkout" checkout --quiet --detach FETCH_HEAD
            mv -T -- "$checkout" "$description" || [[ -s "$description/mjcf/robot_24dof.xml" ]]
        )
    fi
fi
if [[ ! -s "$description/mjcf/robot_24dof.xml" ]]; then
    echo "RP1 model missing from $description/mjcf/robot_24dof.xml" >&2
    exit 1
fi
description="$(realpath -- "$description")"
if [[ ! -f "$cache/python/.mujoco-3.11.0" ]]; then
    python3 -m pip install --disable-pip-version-check --only-binary=:all: --no-deps --upgrade \
        --python-version 3.12 --platform manylinux_2_28_x86_64 --platform manylinux2014_x86_64 \
        --target "$cache/python" mujoco==3.11.0 glfw==2.11.0 PyOpenGL==3.1.10 absl-py==2.5.1 \
        etils==1.14.0 typing-extensions==4.16.0 fsspec==2026.9.0 importlib-resources==6.5.2 zipp==4.1.2
    touch "$cache/python/.mujoco-3.11.0"
fi

if [[ "$web" == true ]]; then echo "RP1 MuJoCo Web console at http://$bind:$port/"; fi
docker run --rm --init --name "$container" "${network[@]}" --cpus "$cpus" --cpu-shares 128 --pull never \
    --user "$(id -u):$(id -g)" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 "${graphics[@]}" "${gpu_options[@]}" \
    -v "$workspace/tools/rp1":/demo:ro -v "$(realpath "$assets")":/rp1:ro -v "$cache":/mujoco:ro \
    -v "$description":/rp1-description:ro "${mounts[@]}" \
    "${LEGBOT_IMAGE:-legbot-jazzy-local:gui}" bash -c '
        set -e
        source /opt/ros/jazzy/setup.bash
        export PYTHONPATH="/demo:/mujoco/python:/rp1/python:${PYTHONPATH:-}"
        if [[ "$1" == true ]]; then
            source /workspace/legbot/install/local_setup.bash
            if [[ "$8" == fast-livo2-livo ]]; then
                source /livo/install/local_setup.bash
            fi
            exec ros2 launch /demo/navigation.launch.py backend:=mujoco scan:="$2" web:="$3" gui:="$4" \
                mujoco_scene:="${5:-terrain}" lidar:="$6" mujoco_max_speed:="${7:-0.35}" slam:="$8"
        fi
        sim_args=()
        if [[ "$4" == true ]]; then sim_args+=(--gui); fi
        if [[ -n "$5" ]]; then sim_args+=(--scene "/demo/scenes/$5.xml"); fi
        exec python3 /demo/mujoco_sim.py /rp1-description/mjcf/robot_24dof.xml /rp1 "${sim_args[@]}"
    ' rp1 "$localize" "$scan" "$web" "$gui" "$scene" "$lidar" "$max_speed" "$slam"
