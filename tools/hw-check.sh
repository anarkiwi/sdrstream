#!/bin/sh
set -eu
usage() {
  cat <<'EOF_USAGE'
Run tests/hardware against a radio attached to the Docker host: build the
images, start sdrstreamd with the host's USB bus, run the tests in the
hwcheck image as an unprivileged user, and tear down.

usage: tools/hw-check.sh [--args DEVICE_ARGS] [--backends uhd,soapy]
           [--vendor DIR] [--run DIR] [--no-build] [-- PYTEST_ARGS...]

  --args      device args (SDRSTREAM_HW_ARGS), default type=b200
  --backends  backends to test (SDRSTREAM_HW_BACKENDS), default uhd,soapy,
              or soapy when the args name a driver
  --vendor    vendor directory mounted at /vendor if it exists,
              default .cache/vendor
  --run       directory for the server socket, default .cache/run
  --no-build  use the images from a previous run

Checks a device lacks (by its radio info capabilities) are skipped; the
RTL-SDR Blog V4 checks run when the device identifies as one. Examples:
  tools/hw-check.sh --args type=b200
  tools/hw-check.sh --args driver=rtlsdr
  tools/hw-check.sh --args driver=rtlsdr,serial=00000001 -- -k v4
EOF_USAGE
}
root=$(cd "$(dirname "$0")/.." && pwd)
args=${SDRSTREAM_HW_ARGS:-type=b200}
backends=${SDRSTREAM_HW_BACKENDS:-}
vendor=$root/.cache/vendor
run=$root/.cache/run
build=1
while [ $# -gt 0 ]; do
  case $1 in
  -h | --help) usage; exit 0 ;;
  --args) args=$2; shift 2 ;;
  --backends) backends=$2; shift 2 ;;
  --vendor) vendor=$2; shift 2 ;;
  --run) run=$2; shift 2 ;;
  --no-build) build=0; shift ;;
  --) shift; break ;;
  *) echo "unknown argument $1" >&2; usage >&2; exit 2 ;;
  esac
done
if [ -z "$backends" ]; then
  case $args in
  *driver=*) backends=soapy ;;
  *) backends=uhd,soapy ;;
  esac
fi
log() { echo "$(date +%H:%M:%S) hw-check: $*" >&2; }

mkdir -p "$run"
vendor_mount=
[ -d "$vendor" ] && vendor_mount="-v $vendor:/vendor:ro"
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
log "starting sdrstreamd ($run${vendor_mount:+, $vendor})"
# shellcheck disable=SC2086
docker run -d --name "$server" \
  -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' \
  $vendor_mount -v "$run:/run/sdrstream" \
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
