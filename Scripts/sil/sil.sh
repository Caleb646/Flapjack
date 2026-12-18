#!/usr/bin/env bash
# One SIL call on this server. remote.sh, the only caller, streams a source
# snapshot in on stdin; this builds the firmware from it in a container, flies
# each plan in a container of its own, and streams every flight's results back
# out on stdout as a tar the moment that flight ends. Nothing about the call
# outlives it, so any number of callers can share a server: the count of running
# flight containers is all they share. See README.md here.
#
#   sil.sh free                                           free flight slots here
#   sil.sh run [-j N] [-b BOARD] [--elf PATH] PLAN... [-- sim args]  build, then fly
#   sil.sh build [board.py build args]                    build only
#   sil.sh stop [ID]                                      stop a call, or list them
#
# run and build read "<bytes>\n<snapshot .tar.gz>" on stdin, then a keepalive
# byte every few seconds (see watch_caller). Progress goes to stderr, because
# stdout carries nothing but result tars.
set -euo pipefail

STATE=$HOME/.flapjack-sil
CALLS=$STATE/calls
# Lock-step makes a starved flight slower, not wrong, so this is a share rather
# than a guarantee: --cpus caps each flight at it, and the slot count (cores /
# this, unless $STATE/slots says otherwise) is how many flights run at once.
CPUS_PER_FLIGHT=2
DEFAULT_BOARD=flapjack-v1
DEFAULT_BUILD=(-b $DEFAULT_BOARD -f r -D sim --single-core)
# The caller sends a keepalive every 5 s (remote.sh feed).
CALLER_TIMEOUT_S=30

die() { echo "sil: $*" >&2; exit 1; }

capacity() {
    local n
    n=$(cat "$STATE/slots" 2>/dev/null || echo $(( $(nproc) / CPUS_PER_FLIGHT )))
    echo $(( n > 0 ? n : 1 ))
}

running() { docker ps -q --filter label=flapjack-sil.flight "$@" | wc -l; }

cmd_free() {
    local f=$(( $(capacity) - $(running) ))
    echo $(( f > 0 ? f : 0 ))
}

cmd_stop() {
    if (( ! $# )); then
        docker ps --filter label=flapjack-sil.call \
            --format '{{.Label "flapjack-sil.call"}}' | sort | uniq -c
        return
    fi
    [[ $1 =~ ^[0-9]{8}-[0-9]{6}-[0-9a-f]{6}$ ]] || die "not a call id: $1"
    local pid
    if pid=$(cat "$CALLS/$1/pid" 2>/dev/null); then kill -TERM "$pid" 2>/dev/null || true; fi
    # A sil.sh killed with -9 never ran its trap, so its containers are still here.
    docker ps -aq --filter "label=flapjack-sil.call=$1" | xargs -r docker rm -f >/dev/null
    rm -rf "${CALLS:?}/$1"
}

cleanup() {
    trap - EXIT INT TERM HUP PIPE
    kill $(jobs -p) 2>/dev/null || true
    docker ps -aq --filter "label=flapjack-sil.call=$call_id" | xargs -r docker rm -f >/dev/null 2>&1 || true
    [[ $call == "$CALLS"/* ]] && rm -rf "$call"
}

# Anything a call left behind because its sil.sh was killed with -9.
prune() {
    docker container prune -f --filter label=flapjack-sil.call --filter until=24h >/dev/null
    find "$CALLS" -mindepth 1 -maxdepth 1 -mmin +1440 -exec rm -rf {} +
}

start_call() {
    call_id=$(date +%Y%m%d-%H%M%S)-$(od -An -N3 -tx1 /dev/urandom | tr -d ' \n')
    call=$CALLS/$call_id
    src=$call/src
    mkdir -p "$src"
    echo $$ >"$call/pid"
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    trap 'exit 141' PIPE
    echo "sil: call $call_id on $(hostname)" >&2
    prune
    exec 3<&0
    receive
    watch_caller
    image
}

receive() {
    local size
    IFS= read -r size <&3 || die "no snapshot on stdin"
    [[ $size =~ ^[0-9]+$ ]] || die "bad snapshot header"
    head -c "$size" <&3 | tar xzf - -C "$src"
    # board.py and CMakeLists.txt look for the toolchain here; the image has it in /opt.
    mkdir -p "$src/Tools"
    ln -s /opt/arm-gnu "$src/Tools/arm-gnu"
}

# ssh runs this without a terminal, so a caller that goes away sends no SIGHUP,
# and one that goes to sleep closes nothing. Without this, a dropped call's
# flights would run on until a write failed, which on a dead peer takes TCP
# ~15 minutes to report.
watch_caller() {
    { while IFS= read -r -t "$CALLER_TIMEOUT_S" -n 1 _ <&3; do :; done
      kill -TERM $$; } >/dev/null 2>&1 &
}

# Tagged by content, so calls carrying different Dockerfiles never retag each other's image.
image() {
    local hash
    hash=$(cat "$src/Scripts/sil/Dockerfile" "$src/pyproject.toml" | tr -d '\r' | sha256sum | cut -c1-12)
    img=flapjack-sil:$hash
    docker image inspect "$img" >/dev/null 2>&1 && return
    echo "sil: building image $img (minutes the first time)" >&2
    docker build -q -t "$img" -f "$src/Scripts/sil/Dockerfile" "$src" >/dev/null &
    wait $!
}

# The snapshot is mounted at its own path so CMake's absolute paths hold in every
# container, and containers run as the caller so the build tree stays removable.
container() {
    docker run --init --label "flapjack-sil.call=$call_id" --user "$(id -u):$(id -g)" -w "$src" "$@"
}

# Result tars share one stdout, so each goes out whole, one at a time.
emit() { flock "$call/emit.lock" "$@"; }

build_fw() {
    local rc=0
    mkdir -p "$call/build"
    echo "sil: building firmware" >&2
    container --rm -v "$src:$src" "$img" python3 Scripts/board.py build "$@" \
        >"$call/build/build.log" 2>&1 &
    wait $! || rc=$?
    cp "$src"/Build/*/*/cmake_*.log "$call/build/" 2>/dev/null || true
    emit tar cf - -C "$call" build
    (( rc == 0 )) || die "firmware build failed, see build/build.log"
}

# Check and start under one lock, or two callers could both see the last free
# slot and both take it. Held for a `docker run -d`, never for a flight.
# 0 = started, 1 = no slot yet, 2 = docker refused.
admit() {
    (
        flock 9
        (( $(running) < $(capacity) )) || exit 1
        (( max_jobs == 0 || $(running --filter "label=flapjack-sil.call=$call_id") < max_jobs )) || exit 1
        container -d --name "$1" --label flapjack-sil.flight=1 --cpus "$CPUS_PER_FLIGHT" \
            --network none -v "$src:$src:ro" -e FLAPJACK_BOARD="$board" \
            ${elf:+-e FLAPJACK_ELF="$src/$elf"} "$img" \
            bash -c 'mkdir -p "$0" && bash Scripts/sil/run-one.sh "$0" "$@" >"$0/run.log" 2>&1
                     rc=$?; echo "$rc" >"$0/exit_code"; exit "$rc"' \
            "/tmp/$2" --plan "$3" "${extra[@]}" >/dev/null || exit 2
    ) 9>"$STATE/admit.lock"
}

fly() {
    local c=flapjack-sil-$call_id-$1 name=$2 plan=$3 st queued=0 rc
    while :; do
        st=0; admit "$c" "$name" "$plan" || st=$?
        (( st == 0 )) && break
        (( st == 1 )) || { echo "sil: $name could not start" >&2; return 1; }
        (( queued )) || echo "sil: $name waiting for a free slot" >&2
        queued=1
        sleep 1
    done
    echo "sil: $name started" >&2
    rc=$(docker wait "$c")
    emit docker cp "$c:/tmp/$name" -
    docker rm "$c" >/dev/null
    echo "sil: $name finished (exit $rc)" >&2
}

cmd_run() {
    local plans=() pids=() i p failed=0
    max_jobs=0 elf="" extra=() board=$DEFAULT_BOARD
    while (( $# )); do
        case $1 in
            -j)    max_jobs=$2; shift 2 ;;
            -b)    board=$2; shift 2 ;;
            --elf) elf=$2; shift 2 ;;
            --)    shift; extra=("$@"); break ;;
            *)     plans+=("$1"); shift ;;
        esac
    done
    (( ${#plans[@]} )) || die "usage: run [-j N] [-b BOARD] [--elf PATH] PLAN... [-- sim args]"
    if (( $(cmd_free) == 0 )); then
        echo "sil: $(hostname) has no free flight slot" >&2
        exit 3
    fi

    start_call
    for i in "${!plans[@]}"; do
        p=${plans[i]}
        [[ -f $src/$p ]] || p=Scripts/sim/plans/$p.yaml
        [[ -f $src/$p ]] || die "no such plan: ${plans[i]}"
        plans[i]=$p
    done
    if [[ -n $elf ]]; then
        [[ -f $src/$elf ]] || die "no such ELF in the snapshot: $elf"
    else
        build_fw -b "$board" "${DEFAULT_BUILD[@]:2}"
    fi

    echo "sil: ${#plans[@]} flight(s), at most $(capacity) at once on this server" >&2
    for i in "${!plans[@]}"; do
        fly "$i" "$(printf %02d "$i")-$(basename "${plans[i]}" .yaml)" "${plans[i]}" &
        pids+=($!)
    done
    for p in "${pids[@]}"; do wait "$p" || failed=1; done
    return $failed
}

cmd_build() {
    (( $# )) || set -- "${DEFAULT_BUILD[@]}"
    start_call
    build_fw "$@"
}

case ${1:-} in
    free|run|build|stop) cmd=$1; shift; "cmd_$cmd" "$@" ;;
    *) die "usage: free | run [-j N] [-b BOARD] [--elf PATH] PLAN... [-- sim args] | build [args] | stop [ID]" ;;
esac
