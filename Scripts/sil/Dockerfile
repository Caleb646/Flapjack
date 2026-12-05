# Runtime for Flapjack Renode SIL runs: Renode, Python with the [sim] extras,
# and cmake/make for `board.py build`. The repo is bind-mounted by sil.sh, never
# copied in, so the image only needs rebuilding when Renode or pyproject.toml
# changes - firmware and script edits are picked up live.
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
