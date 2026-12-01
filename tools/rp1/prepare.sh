#!/usr/bin/env bash
# Prepare local PartyMimic assets for the RP1 Gazebo demo.
set -euo pipefail

if (( $# < 1 || $# > 2 )); then
    echo "Usage: $0 PARTY_MIMIC_CHECKOUT [walk1_subject1.csv]" >&2
    exit 2
fi
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
party="$(realpath "$1")"
walk_csv=
if (( $# == 2 )); then walk_csv="$(realpath "$2")"; test -r "$walk_csv"; fi
assets="${LEGBOT_RP1_ASSETS:-$workspace/.deps/rp1-partymimic}"
mkdir -p "$assets/robot"
assets="$(realpath "$assets")"
mimic_python="${PARTYMIMIC_PYTHON:-$party/.venv/bin/python}"
hht="${HHT:-$party/data/human-humanoid-tools}"
hht_python="${HHT_PYTHON:-$hht/.venv/bin/python}"

for required in "$mimic_python" "$party/checkpoints/rp1_mlp.pt" "$party/tools/export_deploy_onnx.py" \
                "$party/LICENSE" "$party/THIRD_PARTY_NOTICES.md"; do
    if [[ ! -r "$required" ]]; then echo "Missing $required" >&2; exit 1; fi
done
if [[ ! -d "$party/data/rp1_28dof_mjlab/meshes" ]]; then
    echo "Prepare the RP1 description meshes in PartyMimic with tools/download_data.sh." >&2
    exit 1
fi

cp "$party/assets/hhtools_robots/rp1/rp1.urdf" "$party/assets/rp1_28dof_mjlab/rp1_28dof.xml" "$assets/robot/"
cp -a "$party/data/rp1_28dof_mjlab/meshes" "$assets/robot/"
cp "$party/LICENSE" "$party/THIRD_PARTY_NOTICES.md" "$assets/"
if [[ ! -s "$assets/rp1_mlp.onnx" || ! -s "$assets/rp1_mlp.yaml" ]]; then
    (cd "$party" && MOTION_DIR="$party/assets/motions/kneel_crawl/rp1" PYTHONPATH="$party/src" \
        OMP_NUM_THREADS=2 "$mimic_python" tools/export_deploy_onnx.py checkpoints/rp1_mlp.pt "$assets/rp1_mlp.onnx")
fi

if [[ -n "$walk_csv" || ! -s "$assets/motions/walk1_subject1.npz" ]]; then
    if [[ ! -x "$hht_python" || ! -f "$hht/scripts/batch_r2r_retarget.py" || ! -d "$party/data/g1_description/meshes" ]]; then
        echo 'Preparing the reference requires human-humanoid-tools with Newton and the PartyMimic G1 meshes.' >&2
        echo 'Set HHT to its checkout if it is not under PartyMimic/data.' >&2
        exit 1
    fi
    if [[ -z "$walk_csv" ]]; then
        walk_csv="$assets/walk1_subject1.csv"
        if [[ ! -s "$walk_csv" ]]; then
            hf_revision=ce1572906efe6157840e8474d5a0d7aa87481e74
            curl -fsSL --retry 3 -o "$walk_csv.part" \
                "https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset/resolve/$hf_revision/g1/walk1_subject1.csv"
            mv "$walk_csv.part" "$walk_csv"
        fi
    fi
    (cd "$party" && PYTHONPATH="$party/tools/data" HHT="$hht" HHT_PYTHON="$hht_python" \
        "$mimic_python" "$workspace/tools/rp1/retarget_walk.py" "$walk_csv" "$assets/motions/walk1_subject1.npz")
fi

# The Jazzy image uses CPython 3.12 and already includes NumPy and protobuf.
if ! compgen -G "$assets/python/onnxruntime/capi/onnxruntime_pybind11_state.cpython-312-*.so" > /dev/null; then
    python3 -m pip install --disable-pip-version-check --only-binary=:all: --no-deps \
        --python-version 3.12 --platform manylinux_2_28_x86_64 \
        --target "$assets/python" onnxruntime==1.20.1
fi
printf 'RP1 assets are ready at %s\n' "$assets"
