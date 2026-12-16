#!/bin/sh
# Run tests/hardware against a radio attached to the Docker host: build the
# images, start sdrstreamd with the host's USB devices, run the tests in the
# hwcheck image as an unprivileged user, and tear down. Usage:
#   tools/hw-check.sh [--args DEVICE_ARGS] [--backends uhd,soapy]
#       [--vendor DIR] [--run DIR] [--no-build] [-- PYTEST_ARGS...]
# DIR defaults are .cache/vendor and .cache/run in the repository.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
args=${SDRSTREAM_HW_ARGS:-type=b200}
backends=${SDRSTREAM_HW_BACKENDS:-uhd,soapy}
vendor=$root/.cache/vendor
run=$root/.cache/run
build=1
while [ $# -gt 0 ]; do
  case $1 in
  --args) args=$2; shift 2 ;;
  --backends) backends=$2; shift 2 ;;
  --vendor) vendor=$2; shift 2 ;;
  --run) run=$2; shift 2 ;;
  --no-build) build=0; shift ;;
  --) shift; break ;;
  *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
log() { echo "$(date +%H:%M:%S) hw-check: $*" >&2; }

[ -d "$vendor" ] || { log "no vendor directory $vendor"; exit 2; }
mkdir -p "$run"
server=sdrstream-hwcheck
if [ "$build" = 1 ]; then
  for target in sdrstream sdrstreamctl hwcheck; do
    log "building $target"
    docker buildx build --target "$target" --load \
      -t "sdrstream-$target:hwcheck" "$root"
  done
fi

teardown() {
  log "server log:"
  docker logs --tail 40 "$server" 2>&1 | sed 's/^/  /' >&2 || true
  docker rm -f "$server" >/dev/null 2>&1 || true
}
docker rm -f "$server" >/dev/null 2>&1 || true
rm -f "$run/sdrstream.sock"
trap teardown EXIT
log "starting sdrstreamd ($run, $vendor)"
docker run -d --name "$server" --device /dev/bus/usb \
  -v "$vendor:/vendor:ro" -v "$run:/run/sdrstream" \
  sdrstream-sdrstream:hwcheck --unix /run/sdrstream/sdrstream.sock \
  --listen 127.0.0.1:50051 --unix-mode 0666 --status-interval 0 >/dev/null
i=0
while [ ! -S "$run/sdrstream.sock" ] && [ "$i" -lt 100 ]; do
  sleep 0.1
  i=$((i + 1))
done
[ -S "$run/sdrstream.sock" ] || { log "sdrstreamd did not start"; exit 1; }

log "testing $args on $backends"
docker run --rm --network "container:$server" --user 65534:65534 \
  -v "$run:/run/sdrstream" \
  -e SDRSTREAM_HW_ARGS="$args" -e SDRSTREAM_HW_BACKENDS="$backends" \
  -e SDRSTREAM_HW_FREQ -e SDRSTREAM_HW_GAIN -e SDRSTREAM_HW_RATE \
  -e SDRSTREAM_SERVER=unix:/run/sdrstream/sdrstream.sock \
  sdrstream-hwcheck:hwcheck -v -rA "$@"
