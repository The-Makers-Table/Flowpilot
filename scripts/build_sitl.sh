#!/usr/bin/env bash
# Build the ArduCopter simulator used by sim/run_sim.py (Linux, one-time, several minutes).
# Usage: bash scripts/build_sitl.sh [target-dir]     default: ~/ardupilot
set -euo pipefail
VERSION="Copter-4.7.0"          # the firmware version this project targets
DIR="${1:-$HOME/ardupilot}"

command -v g++ >/dev/null || { echo "Install a compiler first: sudo apt install build-essential"; exit 1; }
[[ -d "$DIR/.git" ]] || git clone --depth 1 -b "$VERSION" https://github.com/ArduPilot/ardupilot "$DIR"
cd "$DIR"
git submodule update --init --depth 1 modules/{waf,mavlink,gtest,gbenchmark,littlefs,lwip} \
    modules/DroneCAN/{DSDL,pydronecan,dronecan_dsdlc,libcanard}
python3 -m venv .venv-build
.venv-build/bin/pip install -q "empy==3.3.4" pexpect future lxml pymavlink setuptools packaging dronecan
PATH="$DIR/.venv-build/bin:$PATH"
./waf configure --board sitl
./waf copter
echo
echo "Done. Now run:"
echo "  export ARDUCOPTER_BIN=$DIR/build/sitl/bin/arducopter"
