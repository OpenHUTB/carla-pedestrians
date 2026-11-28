#!/bin/bash
set -e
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
M="$(find_matlab)" || { echo "matlab not found: export MATLAB_BIN=/path/to/matlab" >&2; exit 1; }

cd "$HERE/../../neuro"
DATA=data
BK=data/_p11_backup_20261014
QS=07_test/test_imu_visual_slam/quickstart
for s in Town03 Town05 Town07 Town10HD; do
  d=${DATA}/${s}Data_IMU_Fusion
  echo "########## ${s} ##########"
  cp ${d}/fusion_pose.txt ${BK}/${s}/fp_live_nlm.txt
  cp ${BK}/${s}/fp_head030.txt ${d}/fusion_pose.txt
  (cd ${QS} && ${M} -batch "P2S_${s}" 2>&1 | grep -E "A-fix|完成" | tail -2)
  cp ${BK}/${s}/fp_live_nlm.txt ${d}/fusion_pose.txt
done
echo "SCALE_NLM_AB_DONE"
