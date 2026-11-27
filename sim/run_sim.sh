#!/usr/bin/env bash
# Launch Gazebo with the ring world. Settings (robot count, orientation, camera...) live
# in sim/config.yaml; the model is regenerated from it on every launch.
#   ./sim/run_sim.sh            -> worlds/gantry_ring.sdf
#   ./sim/run_sim.sh <name>     -> worlds/gantry_<name>.sdf
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORLD="${1:-ring}"; shift || true
/usr/bin/python3 "$DIR/tools/make_model.py" --config "$DIR/config.yaml"
export GZ_SIM_RESOURCE_PATH="$DIR/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec gz sim -r "$DIR/worlds/gantry_$WORLD.sdf" "$@"
