#!/usr/bin/env bash
# Reproduce on another Linux desktop (NVIDIA + MotrixSim 1.0 lab):
#   export MOTRIXSIM_LAB_ROOT=/path/to/motrixsim_slam_nav_lab
#   export MOTRIXSIM_PYTHON="$MOTRIXSIM_LAB_ROOT/.venv_1_0/bin/python"
#   ./scripts/sim_slam_desktop.sh
# Opens two windows: MotrixSim (left) and SLAM map (right).
# Render is 1920x1080 at a 60 fps target. Also needs ffmpeg's ffplay and this
# repo's bin/robust_lio_bag_runner (Linux x86_64).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -z "${MOTRIXSIM_LAB_ROOT:-}" ]]; then
  for cand in "$ROOT/../motrixsim_slam_nav_lab" "/home/omah/Work/motrixsim_slam_nav_lab"; do
    if [[ -d "$cand/maps" ]]; then
      MOTRIXSIM_LAB_ROOT="$cand"
      break
    fi
  done
fi
if [[ -z "${MOTRIXSIM_PYTHON:-}" && -n "${MOTRIXSIM_LAB_ROOT:-}" && -x "$MOTRIXSIM_LAB_ROOT/.venv_1_0/bin/python" ]]; then
  MOTRIXSIM_PYTHON="$MOTRIXSIM_LAB_ROOT/.venv_1_0/bin/python"
fi

missing=()
[[ -n "${MOTRIXSIM_PYTHON:-}" && -x "$MOTRIXSIM_PYTHON" ]] || missing+=("MOTRIXSIM_PYTHON (lab .venv_1_0/bin/python)")
[[ -n "${MOTRIXSIM_LAB_ROOT:-}" && -d "$MOTRIXSIM_LAB_ROOT/maps" ]] || missing+=("MOTRIXSIM_LAB_ROOT (directory with maps/)")
[[ -x "$ROOT/bin/robust_lio_bag_runner" ]] || missing+=("bin/robust_lio_bag_runner")
command -v ffplay >/dev/null 2>&1 || missing+=("ffplay (ffmpeg)")
if [[ ${#missing[@]} -gt 0 ]]; then
  printf 'Cannot start. Missing:\n' >&2
  printf '  - %s\n' "${missing[@]}" >&2
  printf 'Example:\n  export MOTRIXSIM_LAB_ROOT=/path/to/motrixsim_slam_nav_lab\n  export MOTRIXSIM_PYTHON="$MOTRIXSIM_LAB_ROOT/.venv_1_0/bin/python"\n  %s\n' "$0" >&2
  exit 1
fi

export MOTRIXSIM_PYTHON MOTRIXSIM_LAB_ROOT
CUDA_DIR="$(find "$(dirname "$MOTRIXSIM_PYTHON")/../lib" -type d -path '*/nvidia/cuda_runtime/lib' 2>/dev/null | head -1 || true)"
if [[ -n "${CUDA_DIR}" ]]; then
  export LD_LIBRARY_PATH="${CUDA_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-1}"
export SDL_VIDEODRIVER="${SDL_VIDEODRIVER:-wayland}"

exec "$MOTRIXSIM_PYTHON" "$ROOT/scripts/sim_slam_desktop.py" "$@"
