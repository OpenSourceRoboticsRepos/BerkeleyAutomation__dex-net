#!/bin/bash
# Run dex-net's upstream unit tests (test/*.py) in a scratch copy of the repo
# (the database test deletes/recreates data/test/database/test.hdf5).
# The database test calls meshlabserver, so it runs under xvfb-run.
set -u
WORK=/tmp/dexnet_tests
rm -rf "$WORK" && cp -r /opt/dex-net "$WORK" && cd "$WORK"
export PYTHONPATH="$WORK/test:${PYTHONPATH:-}"
FAILED=0; SUMMARY=""
for t in learning_test grasping_test database_test; do
  echo "[tests] ===== test/$t.py ====="
  if [ "$t" = database_test ]; then RUN="xvfb-run -a -s '-screen 0 640x480x24'"; else RUN=""; fi
  eval $RUN python2 -m nose -v test/$t.py 2>&1 | tee /tmp/$t.log | grep -v "^WARNING\|^\s*$" | tail -40
  line=$(grep -E "^(OK|FAILED)" /tmp/$t.log | tail -1)
  ran=$(grep -E "^Ran " /tmp/$t.log | tail -1)
  SUMMARY="$SUMMARY $t: ${ran:-no run} ${line:-?};"
  [[ "$line" == OK* ]] || FAILED=1
done
echo "[tests] SUMMARY:$SUMMARY"
exit $FAILED
