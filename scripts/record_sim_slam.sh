#!/usr/bin/env bash
# Record a full MotrixSim SLAM run from the simulator's own frames. No browser.
# Stops when the run finishes (explore + return), not after a fixed clip.
# Usage: record_sim_slam.sh [scene] [out.mp4]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${MOTRIXSIM_PYTHON:-/home/omah/Work/motrixsim_slam_nav_lab/.venv_1_0/bin/python}"
LAB="${MOTRIXSIM_LAB_ROOT:-/home/omah/Work/motrixsim_slam_nav_lab}"
SCENE="${1:-office_0914}"
OUT="${2:-$HOME/motrixsim-slam-1080p60.mp4}"
W="${WIDTH:-1920}"
H="${HEIGHT:-1080}"
FPS="${FPS:-60}"
MAX_TIME="${MAX_TIME:-900}"
RUN="$(mktemp -d /tmp/simslam-rec.XXXXXX)"
SID=""

cleanup() {
  if [[ -n "${SID}" ]]; then
    kill -TERM -- "-${SID}" 2>/dev/null || kill -TERM "${SID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

if [[ ! -x "$PY" ]]; then
  echo "missing MotrixSim python: $PY" >&2
  exit 1
fi
if [[ ! -x "$ROOT/bin/robust_lio_bag_runner" ]]; then
  echo "missing $ROOT/bin/robust_lio_bag_runner" >&2
  exit 1
fi

printf '%s\n' '{"speed":1,"paused":false,"stop":false,"drive_mode":"auto","auto_finish":true}' >"$RUN/control.json"
echo "run $RUN"
echo "out $OUT"

CUDA_DIR="$(find "$(dirname "$PY")/../lib" -type d -path '*/nvidia/cuda_runtime/lib' 2>/dev/null | head -1 || true)"
if [[ -n "${CUDA_DIR}" ]]; then
  export LD_LIBRARY_PATH="${CUDA_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  echo "cuda $CUDA_DIR"
fi
export PY ROOT LAB SCENE RUN W H FPS MAX_TIME OUT
setsid bash -c '
  "$PY" -u "$ROOT/scripts/motrixsim_slam_sim_worker.py" \
    --scene "$SCENE" --lab-root "$LAB" --out-dir "$RUN" \
    --control-file "$RUN/control.json" --drive auto --speed 1 \
    --max-time "$MAX_TIME" --render --render-camera follow \
    --render-width "$W" --render-height "$H" --render-fps "$FPS" \
    --record-mp4 "$OUT" \
    --planner robust_nav --nav-controller holonomic_mpc --nav-pose slam \
    --backend-dir "$ROOT/backend" \
    2>"$RUN/worker.log" \
  | "$ROOT/bin/robust_lio_bag_runner" - "$RUN" \
      --config "$ROOT/config/slam_profiles/motrixsim_r1pro_mid360.yaml" \
      --voxel 0.05 --loop 1 --duration "$MAX_TIME" \
      --control-file "$RUN/control.json" \
      >>"$RUN/runner.log" 2>&1
' &
SID=$!

for _ in $(seq 1 180); do
  if grep -q "NVENC recording" "$RUN/worker.log" 2>/dev/null; then
    break
  fi
  if ! kill -0 "$SID" 2>/dev/null; then
    echo "simulator exited before NVENC started" >&2
    tail -40 "$RUN/worker.log" >&2 || true
    exit 1
  fi
  sleep 1
done
if ! grep -q "NVENC recording" "$RUN/worker.log" 2>/dev/null; then
  echo "NVENC did not start" >&2
  tail -40 "$RUN/worker.log" >&2 || true
  exit 1
fi

while kill -0 "$SID" 2>/dev/null; do
  sleep 2
done

echo "recorded $OUT"
python3 - "$RUN/sim_status.json" <<'PY' || true
import json, sys
d = json.load(open(sys.argv[1]))
r = d.get("render") or {}
print(f"state={d.get('state')} reason={d.get('finished_reason')} sim={d.get('sim_time_s')}s phase={d.get('phase')} render={r.get('size')} @ {r.get('fps')} fps")
PY
