#!/usr/bin/env bash
# Start the RP1 warehouse in Isaac Sim 5.1 using its bundled Jazzy libraries.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
: "${ISAAC_SIM_PATH:?Set ISAAC_SIM_PATH to the Isaac Sim 5.1 installation directory}"
isaac="$(realpath -- "$ISAAC_SIM_PATH")"
bridge="$isaac/exts/isaacsim.ros2.bridge/jazzy"
dependencies="$workspace/.deps/rp1-isaac-python"
if [[ ! -f "$dependencies/onnxruntime/__init__.py" ]]; then
    uv pip install --python "$isaac/kit/python/bin/python3" --target "$dependencies" \
        --no-deps onnxruntime PyYAML packaging protobuf flatbuffers sympy mpmath psutil
fi

# ROS Humble on the host uses Python 3.10. Use the Jazzy packages built for Kit's 3.11.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_LOCALHOST_ONLY
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export PYTHONPATH="$dependencies:$bridge/rclpy"
export LD_LIBRARY_PATH="$bridge/lib"
exec "$isaac/python.sh" "$workspace/tools/rp1/isaac_sim.py" "$@"
