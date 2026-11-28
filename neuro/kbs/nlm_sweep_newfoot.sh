#!/bin/bash
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Locate the MATLAB executable: $MATLAB_BIN, then PATH, then common install roots.
find_matlab() {
  if [ -n "${MATLAB_BIN:-}" ] && [ -x "$MATLAB_BIN" ]; then printf '%s\n' "$MATLAB_BIN"; return 0; fi
  if command -v matlab >/dev/null 2>&1; then command -v matlab; return 0; fi
  for c in "$HOME"/MATLAB/*/bin/matlab /usr/local/MATLAB/*/bin/matlab \
           /opt/MATLAB/*/bin/matlab "$HOME"/MATLAB/*/matlab_*/bin/matlab \
           "$HOME"/下载/MATLAB/*/matlab_*/bin/matlab; do
    [ -x "$c" ] && { printf '%s\n' "$c"; return 0; }
  done
  return 1
}
MATLAB="$(find_matlab)" || { echo "matlab not found: export MATLAB_BIN=/path/to/matlab" >&2; exit 1; }

DS="$1"
if [ -z "$DS" ]; then echo "usage: $0 <dataset>"; exit 1; fi
cd "$HERE/../07_test/test_imu_visual_slam/quickstart" || { echo "quickstart dir not found under $HERE/.." >&2; exit 1; }

n=0
for vt in 0.04 0.06 0.08 0.10 0.12; do
  for ce in 5 10 20 50; do
    n=$((n+1))
    echo ""
    echo "############ [${n}/20] ${DS} VT=${vt} CE=${ce}  $(date '+%m-%d %H:%M:%S') ############"
    SWEEP_DS="$DS" SWEEP_VT="$vt" SWEEP_CE="$ce" "$MATLAB" -batch NLM_SWEEP_NEWFOOT_ONE 2>&1 \
      | grep -E "SAVED|FAILED|RMSE|闭环数|DIAG\]|VT阈值|错误|error" | tail -12
  done
done
echo "=== ${DS} SWEEP ALL DONE $(date '+%m-%d %H:%M:%S') ==="
