#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$root/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
mkdir -p "$root/build"
python3 "$root/scripts/prepare_world.py" "$root/build/test_world.sdf"
exec gz sim -r --render-engine ogre "$@" "$root/build/test_world.sdf"
