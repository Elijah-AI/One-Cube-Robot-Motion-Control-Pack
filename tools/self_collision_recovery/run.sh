#!/usr/bin/env bash
# Example: bash tools/self_collision_recovery/run.sh /tmp/recovery-run 4
set -eo pipefail
output=${1:?Pass an empty output directory for this run}
workers=${2:-4}
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo"
if [[ -f setup_local.bash ]]; then
  source ./setup_local.bash
else
  source ./install/setup.bash
fi
build_dir="$repo/build/motion_control_pkg"
cmake -S src/motion_control_pkg -B "$build_dir" -DWBC_SELF_COLLISION_PROBE=ON
cmake --build "$build_dir" --target self_collision_probe --parallel 1
export LD_LIBRARY_PATH="$build_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"$build_dir/self_collision_probe" "$repo" "$output" "$workers"
python_bin=${WBC_MUJOCO_PYTHON:-"$HOME/miniconda3/envs/mujoco310/bin/python"}
if [[ -z ${WBC_MUJOCO_PYTHON:-} && ! -x "$python_bin" ]]; then
  python_bin=python3
fi
"$python_bin" tools/self_collision_recovery/verify_mujoco.py "$output"
