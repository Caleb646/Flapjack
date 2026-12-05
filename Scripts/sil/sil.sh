#!/usr/bin/env bash
# Parallel Renode SIL flights on any Linux host with Docker, one container per
# flight. Inside, everything still goes through board.py; see README.md here.
#
#   bash Scripts/sil/sil.sh build [board.py build args]   build the firmware
#   bash Scripts/sil/sil.sh run [-j N] [--elf PATH] PLAN... [-- sim args]   (builds first)
#   bash Scripts/sil/sil.sh stop                          kill every SIL container
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/../.." && pwd)
IMAGE=flapjack-sil
# Lock-step (the default) makes a starved run slower, not wrong, so this is
# throughput only. It still gives each run whole cores of its own: a --no-lockstep
# run must keep wall-clock pace or be rejected as "rig underdelivered".
CPUS_PER_RUN=${CPUS_PER_RUN:-2}

die() { echo "sil: $*" >&2; exit 1; }

# The repo is mounted at its own path so CMake caches stay valid inside and out,
# and the container runs as the caller so Build/ stays theirs.
container() {
    docker run --rm --init --label flapjack-sil --user "$(id -u):$(id -g)" -w "$ROOT" "$@"
}

in_repo() {
    local p
    p=$(realpath -e "$1") || die "no such file: $1"
    [[ $p == "$ROOT"/* ]] || die "$1 is outside $ROOT, which is all a run can see"
    echo "$p"
}

# Rebuilt on every call so the image can never lag the Dockerfile; with the
# layer cache warm it costs about a second.
image() {
    docker build -q -f "$ROOT/Scripts/sil/Dockerfile" -t "$IMAGE" "$ROOT" >/dev/null
}

cmd_build() {
    image
    (( $# )) || set -- -b flapjack-v1 -f r -D sim --single-core
    container -v "$ROOT:$ROOT" "$IMAGE" bash -c \
        '[ -x Tools/arm-gnu/bin/arm-none-eabi-gcc ] || python3 Scripts/board.py install
         exec python3 Scripts/board.py build "$@"' build "$@"
}

cmd_run() {
    local jobs=$(( $(nproc) / CPUS_PER_RUN )) elf="" plans=() extra=()
    (( jobs > 0 )) || jobs=1
    while (( $# )); do
        case $1 in
            -j)    jobs=$2; shift 2 ;;
            --elf) elf=$(in_repo "$2"); shift 2 ;;
            --)    shift; extra=("$@"); break ;;
            *)     plans+=("$1"); shift ;;
        esac
    done
    (( ${#plans[@]} )) || die "usage: run [-j N] [--elf PATH] PLAN... [-- sim args]"
    (( jobs * CPUS_PER_RUN <= $(nproc) )) ||
        die "-j $jobs x $CPUS_PER_RUN cpus exceeds $(nproc); lower -j or CPUS_PER_RUN"

    local i p
    for i in "${!plans[@]}"; do
        p=${plans[i]}
        [[ -f $p ]] || p=$ROOT/Scripts/sim/plans/$p.yaml
        plans[i]=$(in_repo "$p")
    done

    local stamp runs
    stamp=$(date +%Y%m%d-%H%M%S)
    runs=$ROOT/Build/sil-runs/$stamp
    mkdir -p "$runs"

    # Always rebuild first (incremental, seconds when nothing changed): with more
    # than one server, the last `build` may have gone to a different one, and a
    # stale ELF flies without complaint.
    if [[ -z $elf ]]; then
        echo "sil: building firmware -> $runs/build.log"
        cmd_build >"$runs/build.log" 2>&1 || die "firmware build failed, see $runs/build.log"
    else
        image
    fi
    echo "sil: ${#plans[@]} flight(s), $jobs at a time, $CPUS_PER_RUN cpus each -> $runs"

    # Run i takes slot i % jobs and waits for the run before it in that slot, so
    # no two runs ever share a cpuset.
    local pids=() rcs=() outs=() slot first out
    for i in "${!plans[@]}"; do
        slot=$(( i % jobs ))
        if (( i >= jobs )); then
            rcs[i-jobs]=0; wait "${pids[i-jobs]}" || rcs[i-jobs]=$?
        fi
        first=$(( slot * CPUS_PER_RUN ))
        out=$runs/$(printf %02d "$i")-$(basename "${plans[i]}" .yaml)
        outs[i]=$out
        mkdir -p "$out"
        echo "sil: start $(basename "$out") on cpus $first-$(( first + CPUS_PER_RUN - 1 ))"
        container --network none --name "flapjack-sil-$stamp-$i" \
            --cpuset-cpus "$first-$(( first + CPUS_PER_RUN - 1 ))" \
            ${elf:+-e FLAPJACK_ELF="$elf"} \
            -v "$ROOT:$ROOT:ro" -v "$out:$out" "$IMAGE" \
            bash Scripts/sil/run-one.sh "$out" --plan "${plans[i]}" "${extra[@]}" \
            >"$out/run.log" 2>&1 &
        pids[i]=$!
    done
    for i in "${!pids[@]}"; do
        [[ -n ${rcs[i]:-} ]] && continue
        rcs[i]=0; wait "${pids[i]}" || rcs[i]=$?
    done

    local failed=0 verdict hz
    printf '\n%-26s %-22s %s\n' run verdict "control rate"
    for i in "${!outs[@]}"; do
        out=${outs[i]}
        hz=$(grep -oE 'actuator frames over .* = [0-9]+ Hz' "$out/bridge.log" 2>/dev/null | grep -oE '[0-9]+ Hz$' || true)
        case ${rcs[i]} in
            0) verdict=pass ;;
            2) verdict="no emulator (run.log)" ;;
            *) verdict="fail (exit ${rcs[i]})" ;;
        esac
        grep -q "rig underdelivered" "$out/bridge.log" 2>/dev/null && verdict="rig underdelivered"
        (( rcs[i] == 0 )) || failed=1
        printf '%-26s %-22s %s\n' "$(basename "$out")" "$verdict" "${hz:--}"
    done
    echo "logs: $runs"
    return $failed
}

cmd_stop() {
    docker ps -q --filter label=flapjack-sil | xargs -r docker rm -f
}

case ${1:-} in
    build|run|stop) cmd=$1; shift; "cmd_$cmd" "$@" ;;
    *) sed -n '2,8p' "$0"; exit 1 ;;
esac
