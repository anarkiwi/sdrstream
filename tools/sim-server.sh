#!/bin/sh
# Run a command against a local sdrstreamd serving the sdrstream_sim radio,
# from a build tree. The server listens on $DIR/sdrstream.sock and
# 127.0.0.1:50051; SDRSTREAM_SERVER points at the socket. Usage:
#   tools/sim-server.sh BUILD_DIR COMMAND [ARGS...]
set -u
build=$(cd "$1" && pwd)
shift
dir=$(mktemp -d)
export SOAPY_SDR_PLUGIN_PATH="$build/soapy_sim/modules"
"$build/src/daemon/sdrstreamd" --unix "$dir/sdrstream.sock" \
  --listen 127.0.0.1:50051 --status-interval 0 --log-level warn &
server=$!
i=0
while [ ! -S "$dir/sdrstream.sock" ] && [ "$i" -lt 100 ]; do
  sleep 0.05
  i=$((i + 1))
done
export SDRSTREAM_SERVER="unix:$dir/sdrstream.sock"
export PATH="$build/src/ctl:$PATH"
"$@"
status=$?
kill "$server"
wait "$server"
rm -rf "$dir"
exit "$status"
