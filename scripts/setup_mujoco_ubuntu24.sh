#!/usr/bin/env bash
# One-time setup of the MuJoCo simulation on Ubuntu 24.04.
# Installs system packages (asks for your password), a Python environment in .venv,
# and builds the ArduPilot simulator in ~/ardupilot unless ARDUCOPTER_BIN is set.
# Usage: bash scripts/setup_mujoco_ubuntu24.sh
set -euo pipefail
cd "$(dirname "$0")/.."
[[ $EUID -eq 0 ]] && SUDO="" || SUDO="sudo"
$SUDO apt-get update -q
$SUDO apt-get install -y -q git build-essential python3-venv python3-dev ffmpeg \
    libegl1 libgl1 libglfw3 libosmesa6 fonts-dejavu-core
python3 -m venv .venv
.venv/bin/pip install -q -r requirements-sim.txt
BIN="${ARDUCOPTER_BIN:-$HOME/ardupilot/build/sitl/bin/arducopter}"
[[ -x "$BIN" ]] || bash scripts/build_sitl.sh "$HOME/ardupilot"
.venv/bin/python -m pytest -q tests
echo
echo "Ready. Fly with a live 3D window:"
echo "  source .venv/bin/activate"
echo "  python sim/run_sim.py --physics mujoco --world two_rooms --view"
