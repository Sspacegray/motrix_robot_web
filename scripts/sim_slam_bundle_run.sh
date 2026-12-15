#!/usr/bin/env bash
# Copy this folder to a Linux machine that already has MotrixSim.
#   python -m pip install -r requirements.txt
# Also needs ffplay (ffmpeg) and a desktop session.
# Optional: MOTRIXSIM_PYTHON=/path/to/python  (must be able to import motrixsim)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v ffplay >/dev/null 2>&1; then
  echo "Install ffmpeg so ffplay is on PATH, then run $0 again." >&2
  exit 1
fi

pick_python() {
  local cand resolved
  for cand in "${MOTRIXSIM_PYTHON:-}" \
    /home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0/bin/python \
    python3; do
    [[ -n "$cand" ]] || continue
    resolved="$(command -v "$cand" 2>/dev/null || true)"
    [[ -n "$resolved" && -x "$resolved" ]] || continue
    if "$resolved" -c "import motrixsim,numpy,PIL,scipy,skimage,yaml" >/dev/null 2>&1; then
      printf '%s\n' "$resolved"
      return 0
    fi
  done
  return 1
}

if ! PY="$(pick_python)"; then
  echo "This machine has no usable MotrixSim Python." >&2
  echo "Set MOTRIXSIM_PYTHON to a python that can import motrixsim, numpy, PIL, scipy, skimage, yaml." >&2
  exit 1
fi

export MOTRIXSIM_LAB_ROOT="$ROOT/lab"
export MOTRIXSIM_PYTHON="$PY"
exec "$ROOT/app/scripts/sim_slam_desktop.sh" "$@"
