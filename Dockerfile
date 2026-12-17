# syntax=docker/dockerfile:1
ARG ALPINE_VERSION=3.25

FROM alpine:${ALPINE_VERSION} AS toolchain
RUN apk add --no-cache build-base cmake git linux-headers pkgconf samurai

FROM toolchain AS uhd
ARG UHD_REF=v4.11.0.0
RUN apk add --no-cache boost-dev grpc-dev grpc-plugins libusb-dev protobuf-dev \
    py3-mako py3-numpy py3-ruamel.yaml py3-setuptools python3
WORKDIR /src
RUN git init -q uhd \
    && git -C uhd fetch -q --depth 1 https://github.com/EttusResearch/uhd "${UHD_REF}" \
    && git -C uhd checkout -q FETCH_HEAD \
    && cmake -S uhd/host -B uhd/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr -DENABLE_PYTHON_API=OFF -DENABLE_EXAMPLES=OFF \
        -DENABLE_TESTS=OFF -DENABLE_MANUAL=OFF -DENABLE_DOXYGEN=OFF \
        -DENABLE_MAN_PAGES=OFF -DCMAKE_FIND_PACKAGE_PREFER_CONFIG=ON \
        -Dprotobuf_MODULE_COMPATIBLE=ON -DProtobuf_PROTOC_EXECUTABLE=/usr/bin/protoc \
        -DGRPC_CPP_PLUGIN=/usr/bin/grpc_cpp_plugin \
    && cmake --build uhd/build \
    && DESTDIR=/out cmake --install uhd/build \
    && cp uhd/host/include/uhd/utils/log_add_impl.hpp /out/usr/include/uhd/utils/

FROM toolchain AS deps
RUN apk add --no-cache \
    bladerf-dev \
    boost-dev \
    cppzmq \
    gcovr \
    grpc-dev \
    grpc-plugins \
    gtest-dev \
    libvolk-dev \
    librtlsdr-dev \
    libusb-dev \
    nlohmann-json \
    pax-utils \
    protobuf-dev \
    soapy-sdr \
    soapy-sdr-dev \
    spdlog-dev \
    yaml-cpp-dev \
    zeromq-dev \
    zstd-dev
COPY --from=uhd /out/ /

FROM deps AS soapy-modules
ARG SOAPY_RTLSDR_REF=soapy-rtl-sdr-0.3.3
ARG SOAPY_UHD_REF=162df5c7ea09750100775d62c4a05be4b312d3fa
ARG SOAPY_BLADERF_REF=soapy-bladerf-0.4.2
WORKDIR /src
RUN set -e; \
    for spec in \
        "SoapyRTLSDR ${SOAPY_RTLSDR_REF}" \
        "SoapyUHD ${SOAPY_UHD_REF}" \
        "SoapyBladeRF ${SOAPY_BLADERF_REF}"; do \
      set -- $spec; \
      git init -q "$1"; \
      git -C "$1" fetch -q --depth 1 "https://github.com/pothosware/$1" "$2"; \
      git -C "$1" checkout -q FETCH_HEAD; \
      cmake -S "$1" -B "$1/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_INSTALL_PREFIX=/usr -DCMAKE_POLICY_VERSION_MINIMUM=3.5; \
      cmake --build "$1/build"; \
      DESTDIR=/out cmake --install "$1/build"; \
    done

FROM deps AS build
ARG SDRSTREAM_COVERAGE=OFF
COPY --from=soapy-modules /out/ /
WORKDIR /src/sdrstream
COPY . .
RUN cmake -S . -B /build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DCMAKE_INSTALL_PREFIX=/usr -DSDRSTREAM_COVERAGE=${SDRSTREAM_COVERAGE} \
    && cmake --build /build \
    && DESTDIR=/out/server cmake --install /build --strip --component server \
    && DESTDIR=/out/ctl cmake --install /build --strip --component ctl \
    && DESTDIR=/out/sim cmake --install /build --strip --component sim
COPY --from=uhd /out/ /out/server/
COPY --from=soapy-modules /out/ /out/server/
RUN rm -rf /out/server/usr/include /out/server/usr/lib/cmake /out/server/usr/lib/pkgconfig \
    && for d in server ctl; do \
      scanelf --nobanner --recursive --needed --format '%n#p' /out/$d \
        | tr ',' '\n' | sort -u | grep -v -e '^$' -e libuhd -e libsdrstream \
        | sed 's/^/so:/' > /out/$d.deps; \
    done

FROM build AS check
RUN ctest --test-dir /build --output-on-failure -j "$(nproc)"

FROM deps AS coverage
COPY --from=soapy-modules /out/ /
WORKDIR /src/sdrstream
COPY . .
RUN cmake -S . -B /build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DSDRSTREAM_COVERAGE=ON \
    && cmake --build /build \
    && cmake --build /build --target coverage

FROM alpine:${ALPINE_VERSION} AS grcompat-deps
RUN apk add --no-cache \
    black \
    gnuradio \
    gr-osmosdr \
    py3-numpy \
    py3-pylint \
    py3-pytest \
    py3-pytest-xdist \
    py3-pyzmq \
    py3-tqdm \
    py3-yaml
ARG PYSAYME_VERSION=0.9.0
RUN python3 -m venv --system-site-packages /venv \
    && /venv/bin/pip install --no-cache-dir "pysayme==${PYSAYME_VERSION}"
ENV PATH=/venv/bin:$PATH \
    HOME=/tmp \
    OMP_NUM_THREADS=2 \
    MKL_NUM_THREADS=2 \
    OPENBLAS_NUM_THREADS=2

FROM grcompat-deps AS grcompat
COPY --from=build /out/ctl.deps /out/server.deps /tmp/
RUN apk add --no-cache $(cat /tmp/ctl.deps /tmp/server.deps) \
    && rm /tmp/ctl.deps /tmp/server.deps
COPY --from=build /out/server/ /
COPY --from=build /out/sim/ /
COPY --from=build /out/ctl/ /
WORKDIR /src/sdrstream
COPY pyproject.toml ./
COPY tools tools
COPY tests/grcompat tests/grcompat
COPY tests/rtltcp_interop tests/rtltcp_interop
COPY tests/hardware tests/hardware
RUN black --check tests/grcompat tests/rtltcp_interop tests/hardware tools \
    && pylint tests/grcompat tests/rtltcp_interop tests/hardware tools \
    && python3 -m pytest -n auto -p xdist --pysayme-behaviour -p no:cacheprovider

FROM alpine:${ALPINE_VERSION} AS dump1090-deps
RUN apk add --no-cache \
    black \
    dump1090 \
    py3-numpy \
    py3-pylint \
    py3-pytest \
    py3-pytest-xdist
ARG PYSAYME_VERSION=0.9.0
RUN python3 -m venv --system-site-packages /venv \
    && /venv/bin/pip install --no-cache-dir "pysayme==${PYSAYME_VERSION}"
ENV PATH=/venv/bin:$PATH \
    HOME=/tmp \
    OMP_NUM_THREADS=2 \
    MKL_NUM_THREADS=2 \
    OPENBLAS_NUM_THREADS=2

FROM dump1090-deps AS dump1090
COPY --from=build /out/ctl.deps /out/server.deps /tmp/
RUN apk add --no-cache $(cat /tmp/ctl.deps /tmp/server.deps) \
    && rm /tmp/ctl.deps /tmp/server.deps
COPY --from=build /out/server/ /
COPY --from=build /out/sim/ /
COPY --from=build /out/ctl/ /
WORKDIR /src/sdrstream
COPY pyproject.toml ./
COPY tests/dump1090 tests/dump1090
RUN black --check tests/dump1090 \
    && pylint tests/dump1090 \
    && python3 -m pytest -n auto -p xdist --pysayme-behaviour -p no:cacheprovider \
        tests/dump1090

FROM alpine:${ALPINE_VERSION} AS sdrstream
COPY --from=build /out/server.deps /tmp/deps
RUN apk add --no-cache python3 py3-requests $(cat /tmp/deps) && rm /tmp/deps
ARG LIBRTLSDR_MIN=2.0.2
RUN v=$(apk info -e -v librtlsdr | sed 's/^librtlsdr-//; s/-r[0-9]*$//') \
    && [ -n "$v" ] && [ "$(apk version -t "$v" "${LIBRTLSDR_MIN}")" != "<" ] \
    || { echo "librtlsdr ${v:-missing}: RTL-SDR Blog V4 support needs librtlsdr >= ${LIBRTLSDR_MIN}" >&2; exit 1; }
COPY --from=build /out/server/ /
RUN mkdir -p /run/sdrstream /vendor
ENV SDRSTREAM_VENDOR=/vendor
EXPOSE 50051
ENTRYPOINT ["/usr/bin/sdrstreamd"]
CMD ["--listen", "0.0.0.0:50051", "--unix", "/run/sdrstream/sdrstream.sock"]

FROM alpine:${ALPINE_VERSION} AS sdrstreamctl
COPY --from=build /out/ctl.deps /tmp/deps
RUN apk add --no-cache $(cat /tmp/deps) && rm /tmp/deps
COPY --from=build /out/ctl/ /
ENTRYPOINT ["/usr/bin/sdrstreamctl"]

FROM sdrstreamctl AS hwcheck
RUN apk add --no-cache dump1090 py3-numpy py3-pytest py3-yaml python3
ENV OMP_NUM_THREADS=2 \
    MKL_NUM_THREADS=2 \
    OPENBLAS_NUM_THREADS=2
WORKDIR /src/sdrstream
COPY pyproject.toml ./
COPY tests/hardware tests/hardware
ENTRYPOINT ["python3", "-m", "pytest", "-p", "no:cacheprovider", "tests/hardware"]
