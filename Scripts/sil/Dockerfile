# Runtime for Flapjack Renode SIL runs: Renode, Python with the [sim] extras,
# and cmake/make plus the ARM toolchain for `board.py build`. Each call's source
# snapshot is bind-mounted by sil.sh, never copied in, so the image only needs
# rebuilding when one of the pinned tools or pyproject.toml changes. sil.sh tags
# it by a hash of this file and pyproject.toml, so calls with different versions
# of either never retag each other's image.
FROM ubuntu:24.04

# 1.17.1 is the oldest release whose platforms/ has the stm32h747.repl and dwt
# declaration flapjack_h7_cm7.repl builds on; 1.16.1 cannot load it. Keep in
# step with RENODE_VERSION in Scripts/board.py (the Windows install).
ARG RENODE_VERSION=1.17.1
# sha256 of renode-${RENODE_VERSION}.linux-portable.tar.gz. Bump together.
ARG RENODE_SHA256=ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c

# iproute2: run-one.sh polls `ss` for Renode's listeners instead of connecting,
# because each Renode socket accepts one client and a probe would take the
# bridge's slot. libicu: the portable .NET runtime inside Renode loads it.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates curl python3 python3-venv cmake make iproute2 libicu74 \
 && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL -o /tmp/renode.tgz \
        "https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode-${RENODE_VERSION}.linux-portable.tar.gz" \
 && echo "${RENODE_SHA256}  /tmp/renode.tgz" | sha256sum -c - \
 && mkdir /opt/renode \
 && tar xzf /tmp/renode.tgz -C /opt/renode --strip-components=1 \
 && rm /tmp/renode.tgz

# Baked in rather than installed into Tools/ on the server, so no two calls ever
# race to download it and the image tag pins it. Keep in step with
# ARM_GNU_VERSION in Scripts/board.py. sil.sh links each call's Tools/arm-gnu
# here, because board.py and CMakeLists.txt both look for it there.
ARG ARM_GNU_VERSION=15.2.1-1.1
# sha256 of xpack-arm-none-eabi-gcc-${ARM_GNU_VERSION}-linux-x64.tar.gz. Bump together.
ARG ARM_GNU_SHA256=da6a49ad4003944b823c6c93702a8787c922ab34bd7e918ec0eaf6933a9b1ff6
RUN curl -fsSL -o /tmp/arm-gnu.tgz \
        "https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v${ARM_GNU_VERSION}/xpack-arm-none-eabi-gcc-${ARM_GNU_VERSION}-linux-x64.tar.gz" \
 && echo "${ARM_GNU_SHA256}  /tmp/arm-gnu.tgz" | sha256sum -c - \
 && mkdir /opt/arm-gnu \
 && tar xzf /tmp/arm-gnu.tgz -C /opt/arm-gnu --strip-components=1 \
 && rm /tmp/arm-gnu.tgz

COPY pyproject.toml /tmp/flapjack/
RUN python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir "/tmp/flapjack[sim]" \
 && rm -rf /tmp/flapjack

# Containers run as the host user (sil.sh passes --user) so Build/ stays theirs;
# that uid has no home here, and Renode and pip both want one.
ENV PATH=/opt/renode:/opt/venv/bin:$PATH \
    HOME=/tmp \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1
