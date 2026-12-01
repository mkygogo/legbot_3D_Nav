#!/usr/bin/env bash
# Start the isolated CPU-only ROS 2 MuJoCo test for RP1.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
cache="$workspace/.deps/rp1-mujoco"
container="${LEGBOT_RP1_MUJOCO_CONTAINER:-legbot-rp1-mujoco}"
if [[ ! -s "$assets/rp1_mlp.yaml" || ! -d "$assets/python/onnxruntime" ]]; then
    echo 'Prepare the RP1 assets using tools/rp1/prepare.sh PARTY_MIMIC_CHECKOUT first.' >&2
    exit 1
fi
"$workspace/tools/rp1/prepare_velocity.sh"

mkdir -p "$cache/model" "$cache/python"
model="$cache/model/robot_24dof.xml"
if [[ ! -s "$model" ]]; then
    revision=7b7d807e52cbec23f22f36444ed3129f082d76ca
    curl -fsSL --retry 3 -o "$model.part" \
        "https://raw.githubusercontent.com/Roboparty/rp1_description/$revision/mjcf/robot_24dof.xml"
    mv "$model.part" "$model"
fi
if [[ ! -f "$cache/python/.mujoco-3.11.0" ]]; then
    python3 -m pip install --disable-pip-version-check --only-binary=:all: --no-deps --upgrade \
        --python-version 3.12 --platform manylinux_2_28_x86_64 --platform manylinux2014_x86_64 \
        --target "$cache/python" mujoco==3.11.0 glfw==2.11.0 PyOpenGL==3.1.10 absl-py==2.5.1 \
        etils==1.14.0 typing-extensions==4.16.0 fsspec==2026.9.0 importlib-resources==6.5.2 zipp==4.1.2
    touch "$cache/python/.mujoco-3.11.0"
fi

docker run --rm --init --name "$container" --network none --cpus 1 --cpu-shares 128 --pull never \
    --user "$(id -u):$(id -g)" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -e MUJOCO_GL=disable -e NVIDIA_VISIBLE_DEVICES=void -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 \
    -v "$workspace/tools/rp1":/demo:ro -v "$(realpath "$assets")":/rp1:ro -v "$cache":/mujoco:ro \
    "${LEGBOT_IMAGE:-legbot-jazzy-local:gui}" bash -c '
        set -e
        source /opt/ros/jazzy/setup.bash
        export PYTHONPATH="/mujoco/python:/rp1/python:${PYTHONPATH:-}"
        exec python3 /demo/mujoco_sim.py /mujoco/model/robot_24dof.xml /rp1
    '
