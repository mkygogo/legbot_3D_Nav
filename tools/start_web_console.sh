#!/usr/bin/env bash
# Start the Web simulation using the local Gazebo/Jazzy Docker image.
set -euo pipefail

usage() {
    echo "Usage: $0 [--gui] [--bind IPv4-address] [--port host-port] [--slam fast-lio|fast-livo2-lio|fast-livo2-livo]"
}

gui=false
bind=''
port=8765
slam=fast-lio
while (( $# )); do
    case "$1" in
        --gui) gui=true; shift ;;
        --bind|--port|--slam)
            if (( $# < 2 )); then usage >&2; exit 2; fi
            case "$1" in
                --bind) bind="$2" ;;
                --port) port="$2" ;;
                --slam) slam="$2" ;;
            esac
            shift 2
            ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
case "$slam" in
    fast-lio|fast-livo2-lio|fast-livo2-livo) ;;
    *) usage >&2; exit 2 ;;
esac
if [[ ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
    echo "Invalid host port: $port" >&2
    exit 2
fi
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
image="${LEGBOT_IMAGE:-legbot-jazzy-local:gui}"
headless_name=legbot-web-console
if [[ "$port" != 8765 ]]; then headless_name+="-$port"; fi
gui_name="$headless_name-gui"
if [[ "$gui" == true ]]; then
    name="$gui_name"
    other="$headless_name"
else
    name="$headless_name"
    other="$gui_name"
fi

container_state() {
    docker container inspect --format '{{.State.Status}}' "$1" 2>/dev/null
}
container_publication() {
    docker container inspect --format '{{with index .HostConfig.PortBindings "8765/tcp"}}{{(index . 0).HostIp}}:{{(index . 0).HostPort}}{{end}}' "$1"
}
container_slam() {
    docker container inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "$1" |
        sed -n 's/^LEGBOT_SLAM=//p'
}

if [[ -z "$bind" ]]; then
    for existing in "$name" "$other"; do
        configured="$(container_publication "$existing" 2>/dev/null || true)"
        if [[ "$configured" == ?*":$port" ]]; then
            bind="${configured%:*}"
            break
        fi
    done
fi
if [[ -z "$bind" ]]; then
    bind="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}' || true)"
    bind="${bind:-127.0.0.1}"
fi
if [[ ! "$bind" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    echo "Expected an IPv4 bind address: $bind" >&2
    exit 2
fi
publication="$bind:$port"
url="http://$publication/"
graphics=()
mode=()
overlay=()
if [[ "$slam" != fast-lio ]]; then
    directory="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
    if [[ ! -f "$directory/install/local_setup.bash" ]]; then
        echo "FAST-LIVO2 overlay is missing under $directory. Run tools/fastlivo2/build.sh first." >&2
        exit 1
    fi
    overlay=(-v "$directory":/livo -e LEGBOT_LIVO2_SETUP=/livo/install/local_setup.bash)
fi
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
    graphics+=(-e DISPLAY="$display" -e XAUTHORITY=/tmp/legbot.Xauthority -e QT_X11_NO_MITSHM=1
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$credentials":/tmp/legbot.Xauthority:ro)
    if command -v glxinfo >/dev/null &&
            glxinfo -B 2>/dev/null | grep -Ei 'OpenGL renderer string:.*(llvmpipe|softpipe|swrast)' >/dev/null; then
        graphics+=(-e LIBGL_ALWAYS_SOFTWARE=1 -e __GLX_VENDOR_LIBRARY_NAME=mesa)
    fi
    if [[ -c /dev/dri/renderD128 && -r /dev/dri/renderD128 && -w /dev/dri/renderD128 ]]; then
        graphics+=(--device /dev/dri/renderD128 --group-add "$(stat -c '%g' /dev/dri/renderD128)")
    fi
    mode=(--gui)
    run=(--rm)
    if [[ -t 0 && -t 1 ]]; then run+=(-it); fi
else
    run=(-d)
    egl_vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    if [[ -r "$egl_vendor" ]]; then
        graphics+=(-v "$egl_vendor":/tmp/legbot-egl.json:ro
            -e __EGL_VENDOR_LIBRARY_FILENAMES=/tmp/legbot-egl.json)
    fi
fi

state="$(container_state "$name" || true)"
other_state="$(container_state "$other" || true)"
for existing in "$name" "$other"; do
    if [[ -n "$(container_state "$existing" || true)" && "$(container_publication "$existing")" != "$publication" ]]; then
        echo "$existing uses $(container_publication "$existing"). Match its --bind or use another --port." >&2
        exit 1
    fi
    if [[ -n "$(container_state "$existing" || true)" ]]; then
        existing_slam="$(container_slam "$existing")"
        if [[ "${existing_slam:-fast-lio}" != "$slam" ]]; then
            echo "$existing uses ${existing_slam:-fast-lio}. Choose a different --port." >&2
            exit 1
        fi
    fi
done
if [[ "$state" == running ]]; then
    echo "Web console already running at $url"
    exit 0
fi
if [[ "$gui" == true || -z "$state" ]]; then
    docker image inspect "$image" >/dev/null
fi
if [[ "$other_state" == running ]]; then
    echo 'Switching display mode and restarting the simulation.'
    docker stop --timeout 12 "$other" >/dev/null
fi
if [[ "$gui" == false && -n "$state" ]]; then
    docker start "$name" >/dev/null
    echo "Web console at $url"
    exit 0
fi

echo "Web console at $url"
docker run "${run[@]}" --init --name "$name" --gpus all --shm-size=512m \
    "${graphics[@]}" "${overlay[@]}" --user "$(id -u):$(id -g)" -p "$publication:8765" \
    -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
    -e ROS_DOMAIN_ID=87 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION="$name" \
    -e XDG_CACHE_HOME=/tmp/legbot-cache -e XDG_CONFIG_HOME=/tmp/legbot-config \
    -e LEGBOT_SLAM="$slam" \
    -v "$workspace":/workspace/legbot -w /workspace/legbot "$image" \
    bash tools/run_web_simulation.sh 0.0.0.0 8765 "${mode[@]}" "--slam=$slam"
