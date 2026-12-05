#!/bin/bash
# Default container command: upstream unit tests + Dex-Net 1.0 MAB grasp demo.
set -u
/opt/demo/run_tests.sh; T=$?
python2 /opt/demo/mab_grasp_demo.py "$@"; D=$?
echo "[demo] unit tests exit=$T, MAB demo exit=$D"
if [ $T -eq 0 ] && [ $D -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
