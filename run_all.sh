#!/usr/bin/env bash
# Reproduce every accepted gate in MATLAB and Python and cross-check them.
# Usage: ./run_all.sh [gates...]   (default: g1 g2 g3 g4 g5 ...)
set -euo pipefail
cd "$(dirname "$0")"
PY=.venv/bin/python
MATLAB=${MATLAB:-/Applications/MATLAB_R2025b.app/bin/matlab}
GATES=${*:-"g1 g2 g3 g4 g5 g6 g7"}
ANIM_g4="S2circ:LQI-diff S1c:LQR-diff"; ANIM_g5="S5b:LQR-kf S2circ:LQR-kf"
ANIM_g6="S4scurve:LQR-kf+FFp S4scurve:LQR-kf"
echo "== tests"; $PY -m pytest -q
ML="cd matlab; setup_paths; run_all_tests;"
for g in $GATES; do
  case $g in
    g1) ML="$ML g1_linear_analysis; export_designs;";;
    g2) ML="$ML g2_openloop;";;
    g7) ML="$ML g7_robustness;";;
    *)  ML="$ML run_control_matrix('$g');";;
  esac
done
echo "== MATLAB"; $MATLAB -batch "$ML" | grep -E "PASSED|rror" || true
for g in $GATES; do
  echo "== Python $g"
  case $g in
    g1) $PY python/scripts/g1_linear_analysis.py | tail -1; $PY python/scripts/export_designs.py | tail -1;;
    g2) $PY python/scripts/g2_openloop.py > /dev/null; $PY python/scripts/crosscheck_csv.py g2 | tail -1;;
    g7) $PY python/scripts/g7_robustness.py > /dev/null; $PY python/scripts/crosscheck_csv.py g7 | tail -1;;
    *)  v="ANIM_$g"; $PY python/scripts/run_control_matrix.py $g --animate ${!v:-} > /dev/null
        $PY python/scripts/crosscheck_csv.py $g | grep -cE "^PASS" | xargs echo "  PASS lines:"; $PY python/scripts/crosscheck_csv.py $g | grep -E "FAIL|MISSING|metrics" || true;;
  esac
done
