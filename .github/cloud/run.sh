#!/usr/bin/env bash
# ARGS="<suite> [launch args...]": run_suite.sh refuses any other process naming amcl.
set -eo pipefail
source "$(dirname "$0")/env.sh"
source install/setup.bash
here=src/sim/.github/cloud
set -- $ARGS
suite=$1; shift
rc=0
if [ "$suite" = simtest ]; then
  colcon build --packages-select sim --cmake-args -DBUILD_TESTING=ON > "$OUT/build.log" 2>&1
  colcon test --packages-select sim > "$OUT/test.log" 2>&1 || rc=1
  colcon test-result --test-result-base build/sim | tee "$OUT/result.txt" || rc=1
elif [ "$suite" = looks ]; then
  python3 $here/looks_bench.py "$OUT" "$@" || rc=$?
else
  if [[ "$suite" == mcb_* ]]; then
    set -- "$@" backend:=hosted headless:=true
    if [ -n "$RECORD" ]; then
      python3 $here/record.py "$OUT/tracks.jsonl" & recorder=$!
    fi
  fi
  src/sim/tools/run_suite.sh "$suite" "log_dir:=$OUT/run" "$@" || rc=$?
  [ -z "$recorder" ] || kill -INT $recorder || true
fi
chmod -R a+rX "$OUT"
exit $rc
