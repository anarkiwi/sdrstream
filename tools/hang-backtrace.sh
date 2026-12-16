#!/bin/sh
# Run a command repeatedly; if a run exceeds the time limit, print every
# thread's backtrace (gdb) and stop. Usage:
#   tools/hang-backtrace.sh RUNS SECONDS COMMAND [ARGS...]
set -u
runs=$1
limit=$2
shift 2
i=1
while [ "$i" -le "$runs" ]; do
  "$@" >/dev/null 2>&1 &
  pid=$!
  waited=0
  while kill -0 "$pid" 2>/dev/null; do
    if [ "$waited" -ge "$((limit * 10))" ]; then
      echo "run $i/$runs hung after ${limit}s; backtraces of pid $pid:"
      gdb -p "$pid" -batch -ex 'thread apply all bt' 2>/dev/null
      kill -9 "$pid"
      exit 1
    fi
    sleep 0.1
    waited=$((waited + 1))
  done
  wait "$pid"
  status=$?
  if [ "$status" -ne 0 ]; then
    echo "run $i/$runs failed with status $status"
    exit "$status"
  fi
  printf '\rrun %d/%d ok' "$i" "$runs"
  i=$((i + 1))
done
echo
