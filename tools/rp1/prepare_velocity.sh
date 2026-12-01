#!/usr/bin/env bash
# Fetch the published robot velocity policy used by the RP1 simulation.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
revision=658640b872ba33d6d0257dc0a60c0e28a49ebf4d
source_url="https://raw.githubusercontent.com/Roboparty/roboparty_inference/$revision"
mkdir -p "$assets/velocity"
fetch() {
    local source_path="$1" output="$2"
    if [[ ! -s "$output" ]]; then
        curl -fsSL --retry 3 -o "$output.part" "$source_url/$source_path"
        mv -- "$output.part" "$output"
    fi
}
fetch robots/rp1_24dof/configs/default.yaml "$assets/velocity/default.yaml"
fetch robots/rp1_24dof/models/policy.onnx "$assets/velocity/policy.onnx"
fetch LICENSE "$assets/velocity/LICENSE"
