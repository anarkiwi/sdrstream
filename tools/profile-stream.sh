#!/bin/sh
# CPU of a local sdrstreamd serving the sdrstream_sim ADS-B radio while
# sdrstreamctl rx receives SECONDS of CU8 at 2.4 Msps with RX_ARGS, per
# server thread, from a build tree; with PERF=1, also a perf profile of the
# server written to $OUT/perf.data and summarised. Run in the build
# container (tools/dev-build.sh --shell tools/profile-stream.sh ...).
#   tools/profile-stream.sh BUILD_DIR SECONDS [RX_ARGS...]
# e.g. tools/profile-stream.sh build-docker 10 --compress zstd --squelch-auto
set -eu
build=$(cd "$1" && pwd)
seconds=$2
shift 2
out=${OUT:-$build/profile}
mkdir -p "$out"
config=$out/adsb.yaml
cat >"$config" <<EOF
radio_id: adsb
backend: SOAPY
driver_args: driver=sdrstream_sim,serial=profile,signal=adsb
channels:
  - channel: 0
    freq: 1090000000
    rate: 2400000
EOF
rate=2400000
dir=$(mktemp -d)
export SOAPY_SDR_PLUGIN_PATH="$build/soapy_sim/modules"
"$build/src/daemon/sdrstreamd" --unix "$dir/sdrstream.sock" \
  --status-interval 0 --log-level warn &
server=$!
trap 'kill $server 2>/dev/null; wait $server 2>/dev/null; rm -rf "$dir"' EXIT
i=0
while [ ! -S "$dir/sdrstream.sock" ] && [ "$i" -lt 100 ]; do
  sleep 0.05
  i=$((i + 1))
done

# utime + stime ticks of each thread of the server, "tid name ticks".
ticks() {
  for t in /proc/"$server"/task/*; do
    tid=${t##*/}
    stat=$(cat "$t/stat" 2>/dev/null) || continue
    name=${stat#*(}
    name=${name%%)*}
    rest=${stat##*) }
    # shellcheck disable=SC2086
    set -- $rest
    echo "$tid $name $((${12} + ${13}))"
  done
}

"$build/src/ctl/sdrstreamctl" rx -s "unix:$dir/sdrstream.sock" -c "$config" \
  --format cu8 --nsamples $((rate * (seconds + 2))) -o /dev/null --raw -q "$@" &
rx=$!
# Past radio open and the squelch's first noise window.
sleep 2
ticks >"$out/before"
if [ "${PERF:-0}" = 1 ]; then
  perf record -q -g -p "$server" -o "$out/perf.data" -- sleep "$seconds" \
    >/dev/null 2>&1
else
  sleep "$seconds"
fi
ticks >"$out/after"
wait "$rx"
hz=$(getconf CLK_TCK)
echo "server CPU over ${seconds}s (% of one core) with: $*"
awk -v hz="$hz" -v s="$seconds" '
  NR == FNR { b[$1] = $3; next }
  { d = $3 - b[$1]; if (d > 0) { printf "  %-8s %-16s %6.1f%%\n", $1, $2, 100 * d / hz / s; t += d } }
  END { printf "  %-25s %6.1f%%\n", "total", 100 * t / hz / s }
' "$out/before" "$out/after"
if [ "${PERF:-0}" = 1 ]; then
  perf report -i "$out/perf.data" --no-children --sort comm,dso,sym \
    --percent-limit 1 --stdio -g none 2>/dev/null | grep -v '^#' | sed '/^$/d'
fi
