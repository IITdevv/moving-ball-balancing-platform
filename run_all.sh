#!/usr/bin/env bash
# Reproduce every accepted gate in MATLAB and Python and cross-check them.
# Usage: ./run_all.sh [gates...]   (default: g1 g2 g3 g4 g5 ...)
set -euo pipefail
cd "$(dirname "$0")"
PY=.venv/bin/python
MATLAB=${MATLAB:-/Applications/MATLAB_R2025b.app/bin/matlab}
GATES=${*:-"g1 g2 g3 g4 g5 g6 g7 shape1 shape2 ctrl report hw"}
ANIM_g4="S2circ:LQI-diff S1c:LQR-diff"; ANIM_g5="S5b:LQR-kf S2circ:LQR-kf"
ANIM_g6="S4scurve:LQR-kf+FFp S4scurve:LQR-kf"
echo "== tests"; $PY -m pytest -q
ML="cd matlab; setup_paths; run_all_tests;"
for g in $GATES; do
  case $g in
    g1) ML="$ML g1_linear_analysis; export_designs;";;
    g2) ML="$ML g2_openloop;";;
    g7) ML="$ML g7_robustness;";;
    report) ML="$ML verify_simulink;";;
    ctrl) ML="$ML controller_crosscheck;";;
    hw) ML="$ML stage2_full2_check;";;   # MATLAB side of the second-order-servo cross-check
    *)  ML="$ML run_control_matrix('$g');";;
  esac
done
# the controller cross-check inputs are written by Python and read by MATLAB
case " $GATES " in *" ctrl "*) $PY python/scripts/controller_crosscheck.py > /dev/null;; esac
echo "== MATLAB"; $MATLAB -batch "$ML" | grep -E "PASSED|rror" || true
for g in $GATES; do
  echo "== Python $g"
  case $g in
    g1) $PY python/scripts/g1_linear_analysis.py | tail -1; $PY python/scripts/export_designs.py | tail -1;;
    g2) $PY python/scripts/g2_openloop.py > /dev/null; $PY python/scripts/crosscheck_csv.py g2 | tail -1;;
    g7) $PY python/scripts/g7_robustness.py > /dev/null; $PY python/scripts/crosscheck_csv.py g7 | tail -1;;
    ctrl) $PY python/scripts/controller_crosscheck.py --compare | tail -1;;
    hw)   $PY python/scripts/contact_study.py > /dev/null; $PY python/scripts/validity_table.py > /dev/null
          $PY python/scripts/hardware_sizing.py | tail -3;;
    report) $PY python/scripts/actuator_sizing.py > /dev/null; $PY python/scripts/make_report_figures.py > /dev/null; $PY python/scripts/make_report_figures.py --slides
            $PY python/scripts/make_demo_video.py; cat results/simulink_crosscheck.txt
            (cd report && tectonic -X compile ieee_report.tex && tectonic -X compile presentation.tex) 2>&1 | grep -E "Writing|error";;
    *)  v="ANIM_$g"; $PY python/scripts/run_control_matrix.py $g --animate ${!v:-} > /dev/null
        $PY python/scripts/crosscheck_csv.py $g | grep -cE "^PASS" | xargs echo "  PASS lines:"; $PY python/scripts/crosscheck_csv.py $g | grep -E "FAIL|MISSING|metrics" || true;;
  esac
done
