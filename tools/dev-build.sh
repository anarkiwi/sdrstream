#!/bin/sh
# Incremental build and test in the Dockerfile's dependency stage, with the
# checkout bind-mounted and the build tree kept in build-docker/.
#
#   tools/dev-build.sh                  # configure, build, run all tests
#   tools/dev-build.sh -R squelch       # build, run tests matching a regex
#   tools/dev-build.sh --no-test        # build only
#   tools/dev-build.sh --shell CMD...   # run CMD in the build container
#
# SDRSTREAM_DEV_IMAGE overrides the image tag; SDRSTREAM_DEV_REBUILD=1
# rebuilds it after a Dockerfile change.
set -eu

src=$(cd "$(dirname "$0")/.." && pwd)
image=${SDRSTREAM_DEV_IMAGE:-sdrstream-dev:soapy}
build=build-docker

if [ "${SDRSTREAM_DEV_REBUILD:-0}" = 1 ] || ! docker image inspect "$image" >/dev/null 2>&1; then
  docker buildx build --target soapy-modules -t "$image" --load "$src"
fi
mkdir -p "$src/$build"

run() {
  docker run --rm -v "$src:/src" -w /src -e CTEST_OUTPUT_ON_FAILURE=1 \
    -e OWNER="$(id -u):$(id -g)" -e BUILD="$build" "$image" \
    sh -c 'cp -a /out/. / && { "$@"; rc=$?; chown -R "$OWNER" "/src/$BUILD"; exit $rc; }' sh "$@"
}

case "${1:-}" in
--shell)
  shift
  run "$@"
  exit
  ;;
esac

run sh -c "cmake -S . -B $build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null && cmake --build $build"
case "${1:-}" in
--no-test) ;;
*) run ctest --test-dir "$build" -j "$(nproc)" --progress "$@" ;;
esac
