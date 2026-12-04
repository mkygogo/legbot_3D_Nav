#!/usr/bin/env bash
# Prepare the pinned FAST-LIVO2 overlay for Legbot's Jazzy container.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
directory="${LEGBOT_LIVO2_DIR:-$workspace/.deps/fast_livo2}"
image="${LEGBOT_IMAGE:-legbot-jazzy-local:gui}"
mkdir -p "$directory"
directory="$(realpath "$directory")"
suite_commit=202b943b16f48321d8c4f9f623e7eeeb0485ea60
upstream_commit=0d2c0346107b75b59934975adec9a6eeeb913c64
vikit_commit=4b7abc838f5d2ca9137f70f122eaaeff9eaf0f50
sophus_commit=de0f8d3d92bf776271e16de56d1803940ebccab9
pipeline=src/pipelines/fast-livo2-demo
source="$directory/intel/$pipeline/FAST-LIVO2"

clone_ref() {
    local url="$1" dest="$2" ref="$3"
    if [[ ! -d "$dest/.git" ]]; then
        git -c init.defaultBranch=main init -q "$dest"
        git -C "$dest" remote add origin "$url"
    fi
    if ! git -C "$dest" cat-file -e "$ref^{commit}" 2>/dev/null; then
        git -C "$dest" fetch --depth 1 --filter=blob:none origin "$ref"
    fi
    if [[ "$(git -C "$dest" rev-parse HEAD 2>/dev/null || true)" != "$ref" ]]; then
        git -C "$dest" checkout --detach "$ref"
    fi
}

suite="$directory/intel"
if [[ ! -d "$suite/.git" ]]; then
    git -c init.defaultBranch=main init -q "$suite"
    git -C "$suite" remote add origin https://github.com/open-edge-platform/robotics-ai-suite.git
    git -C "$suite" fetch --depth 1 --filter=blob:none origin "$suite_commit"
    git -C "$suite" sparse-checkout set "$pipeline"
    git -C "$suite" checkout --detach "$suite_commit"
fi
test "$(git -C "$suite" rev-parse HEAD)" = "$suite_commit"
if [[ ! -f "$source/CMakeLists.txt" ]]; then
    git -C "$suite" submodule update --init --depth 1 "$pipeline/FAST-LIVO2"
fi
if [[ "$(git -C "$source" rev-parse HEAD)" == "$upstream_commit" ]]; then
    git -C "$source" -c user.name='Legbot build' -c user.email='local@invalid' am --keep-cr \
        "$suite/$pipeline"/patches/000*.patch
fi
git -C "$source" merge-base --is-ancestor "$upstream_commit" HEAD
clone_ref https://github.com/Robotic-Developer-Road/rpg_vikit.git "$directory/vikit" "$vikit_commit"
clone_ref https://github.com/strasdat/Sophus.git "$directory/Sophus" "$sophus_commit"

apply_patch_once() {
    local dest="$1" patch="$2"
    if ! git -C "$dest" apply --reverse --check "$patch" 2>/dev/null; then
        git -C "$dest" apply "$patch"
    fi
}
rgb_patch="$workspace/tools/fastlivo2/gazebo-rgb.patch"
mid360_patch="$workspace/tools/fastlivo2/rp1-mid360.patch"
# The RGB patch extends the existing Gazebo publication, including on upgrades.
if ! git -C "$source" apply --reverse --check "$mid360_patch" 2>/dev/null; then
    if ! git -C "$source" apply --reverse --check "$rgb_patch" 2>/dev/null; then
        apply_patch_once "$source" "$workspace/tools/fastlivo2/gazebo-xyzi.patch"
        git -C "$source" apply "$rgb_patch"
    fi
    apply_patch_once "$source" "$workspace/tools/fastlivo2/gazebo-limits.patch"
    git -C "$source" apply "$mid360_patch"
fi
apply_patch_once "$directory/vikit" "$workspace/tools/fastlivo2/vikit-jazzy.patch"

docker run --rm -i --user "$(id -u):$(id -g)" \
    -v "$workspace":/workspace/legbot -v "$directory":/livo -w /workspace/legbot "$image" bash -s <<'CONTAINER'
set -eo pipefail
source tools/env.sh
cmake -S /livo/Sophus -B /livo/build-sophus -DCMAKE_INSTALL_PREFIX=/livo/sophus-install \
    -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
cmake --install /livo/build-sophus
cd /livo
export CMAKE_PREFIX_PATH="/livo/sophus-install:${CMAKE_PREFIX_PATH:-}"
export CPLUS_INCLUDE_PATH=/livo/sophus-install/include
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --executor sequential --base-paths /livo/vikit/vikit_common /livo/vikit/vikit_ros \
    /livo/intel/src/pipelines/fast-livo2-demo/FAST-LIVO2 --packages-up-to fast_livo2 \
    --cmake-args -Dvikit_common_DIR=/livo/build/vikit_common -DBUILD_TESTING=OFF \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DENABLE_PERFRAME_TIMING=ON
CONTAINER
touch "$directory/install/.legbot-rp1-mid360"
