#!/usr/bin/env bash
# Run the prepared RP1 reference in Gazebo Harmonic.
set -euo pipefail

usage() { echo "Usage: $0 [--gui] [--motion RP1_REFERENCE.npz]"; }
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
motion="$assets/motions/walk1_subject1.npz"
gui=()
while (( $# )); do
    case "$1" in
        --gui) gui=(--gui) ;;
        --motion)
            if (( $# < 2 )); then usage >&2; exit 2; fi
            motion="$2"
            shift
            ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

if [[ ! -s "$assets/rp1_mlp.onnx" || ! -s "$assets/rp1_mlp.yaml" || ! -d "$assets/python/onnxruntime" ||
      ! -s "$assets/robot/rp1.urdf" || ! -s "$assets/robot/rp1_28dof.xml" || ! -s "$motion" ]]; then
    echo 'RP1 assets or reference are missing. Run tools/rp1/prepare.sh PARTY_MIMIC_CHECKOUT first.' >&2
    exit 1
fi
assets="$(realpath "$assets")"
motion="$(realpath "$motion")"
graphics=()
if (( ${#gui[@]} )); then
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
echo "RP1 walking demo logs: $output"
docker run --rm --init --network none --user "$(id -u):$(id -g)" \
    -e GZ_IP=127.0.0.1 -e GZ_PARTITION=legbot-rp1 "${graphics[@]}" \
    -v "$workspace/tools/rp1":/demo:ro -v "$assets":/rp1:ro -v "$motion":/motion.npz:ro \
    -v "$output":/logs "${LEGBOT_IMAGE:-legbot-jazzy-local:gui}" \
    bash -c 'source /opt/ros/jazzy/setup.bash
             export PYTHONPATH="/rp1/python:${PYTHONPATH:-}"
             exec python3 /demo/simulation.py /rp1 /motion.npz /logs "$@"' rp1 "${gui[@]}"
