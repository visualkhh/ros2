# Pi (pak: Ubuntu 26.04 arm64) 용 srf_recycling_ws_real 을 PC (x86) 에서 크로스 컴파일하는 이미지.
#   Pi 와 같은 배포판 (resolute) 이라 glibc · libstdc++ · libjpeg 버전이 Pi 와 맞는다. 쓰는 법: ./build-pi.sh
FROM ubuntu:26.04
ARG DEBIAN_FRONTEND=noninteractive
RUN set -e; f=/etc/apt/sources.list.d/ubuntu.sources; \
    sed -i '/^Types:/a Architectures: amd64' "$f"; \
    . /etc/os-release; c="$VERSION_CODENAME"; \
    printf 'Types: deb\nURIs: http://ports.ubuntu.com/ubuntu-ports/\nSuites: %s %s-updates %s-security\nComponents: main universe\nArchitectures: arm64\nSigned-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg\n' "$c" "$c" "$c" > /etc/apt/sources.list.d/arm64.sources; \
    dpkg --add-architecture arm64; apt-get update; \
    apt-get install -y --no-install-recommends cmake make pkg-config git ca-certificates file \
      gcc-aarch64-linux-gnu g++-aarch64-linux-gnu binutils-aarch64-linux-gnu \
      libjpeg-dev:arm64 zlib1g-dev:arm64 libzstd-dev:arm64 libusb-1.0-0-dev:arm64 libudev-dev:arm64; \
    rm -rf /var/lib/apt/lists/*
COPY aarch64.cmake /opt/aarch64.cmake
ENV CMAKE_TOOLCHAIN_FILE=/opt/aarch64.cmake \
    PKG_CONFIG_LIBDIR=/usr/lib/aarch64-linux-gnu/pkgconfig:/usr/share/pkgconfig:/opt/pi/lib/pkgconfig \
    PKG_CONFIG_SYSROOT_DIR=/
