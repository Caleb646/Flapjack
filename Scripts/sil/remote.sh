#!/usr/bin/env bash
# One SIL call against THIS working tree, uncommitted edits included: the tree
# is snapshotted, sent to a SIL server, built and flown there, and each flight's
# results land in Build/sil-runs/<stamp>/ here as it finishes. The server keeps
# nothing, so any number of callers (people or Claude sessions, from any
# checkout) can share the servers at once. Works from Git Bash on Windows or
# from any Linux box.
#
#   bash Scripts/sil/remote.sh run [-j N] [-b BOARD] [--elf PATH] PLAN... [-- sim args]
#   bash Scripts/sil/remote.sh build [board.py build args]
#   bash Scripts/sil/remote.sh stop HOST [ID]     stop a call, or list HOST's calls
#
# Servers are ssh aliases (FLAPJACK_SIL_HOST replaces the list), so no address
# lives in the repo. A call goes to the reachable server with the most free
# flight slots. Exits 3 when none is reachable or every one is full, which is
# the cue to fall back to a local `board.py renode` + `board.py sim`.
set -euo pipefail

HOSTS=${FLAPJACK_SIL_HOST:-flapjack-sil-primary flapjack-sil-secondary}
cd "$(dirname "$0")/../.."
SIL=$(cat Scripts/sil/sil.sh)

# sil.sh travels with every command, so a server keeps no checkout and always
# runs the caller's own copy.
on() {
    local host=$1; shift
    ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
        "$host" "bash -c $(printf %q "$SIL") sil.sh $(printf '%q ' "$@")"
}

rel() {
    local r
    r=$(realpath --relative-to=. "$1")
    [[ $r != ../* ]] || { echo "remote: $1 is outside the repo, which is all a call can see" >&2; exit 1; }
    echo "$r"
}

# The snapshot, then a keepalive byte every 5 s for as long as the call runs:
# sil.sh ends the call when they stop arriving or stdin closes (watch_caller),
# so killing this is how the trap ends a call. Once ssh exits, the next printf
# fails and this ends itself.
feed() {
    echo "$BASHPID" >"$feedpid"
    printf '%s\n' "$(wc -c <"$snap")"
    cat "$snap"
    while sleep 5; do printf x 2>/dev/null || return 0; done
}

summarize() {
    local failed=0 d name rc hz verdict
    printf '\n%-26s %-22s %s\n' run verdict "control rate"
    for d in "$out"/*/; do
        name=$(basename "$d")
        [[ $name == build ]] && continue
        rc=$(cat "$d/exit_code" 2>/dev/null || echo none)
        hz=$(grep -oE 'actuator frames over .* = [0-9]+ Hz' "$d/bridge.log" 2>/dev/null | grep -oE '[0-9]+ Hz$' || true)
        case $rc in
            0)    verdict=pass ;;
            2)    verdict="no emulator (run.log)" ;;
            none) verdict="no result" ;;
            *)    verdict="fail (exit $rc)" ;;
        esac
        grep -q "rig underdelivered" "$d/bridge.log" 2>/dev/null && verdict="rig underdelivered"
        [[ $rc == 0 ]] || failed=1
        printf '%-26s %-22s %s\n' "$name" "$verdict" "${hz:--}"
    done
    return $failed
}

cmd=${1:-}
case $cmd in
    stop)
        (( $# >= 2 )) || { echo "usage: remote.sh stop HOST [ID]" >&2; exit 1; }
        exec ssh -o BatchMode=yes "$2" "bash -c $(printf %q "$SIL") sil.sh stop $(printf '%q ' "${@:3}")" ;;
    run|build) shift ;;
    *) sed -n '2,16p' "$0"; exit 1 ;;
esac

# Plan and ELF paths go to the server relative to the repo root. An ELF lives
# under the ignored Build/, so it is added to the snapshot by name.
args=() elf="" sim_args=0
while (( $# )); do
    a=$1; shift
    if [[ $a == --elf ]] && (( !sim_args )); then
        elf=$(rel "$1"); shift
        args+=(--elf "$elf")
        continue
    fi
    [[ $a == -- ]] && sim_args=1
    [[ -f $a ]] && a=$(rel "$a")
    args+=("$a")
done

cands=()
for h in $HOSTS; do
    if f=$(on "$h" free 2>/dev/null); then
        echo "remote: $h has $f free flight slot(s)" >&2
        if [[ $cmd == build ]] || (( f > 0 )); then cands+=("$f $h"); fi
    else
        echo "remote: $h is unreachable" >&2
    fi
done
(( ${#cands[@]} )) || { echo "remote: no SIL server reachable with a free slot (tried: $HOSTS)" >&2; exit 3; }
mapfile -t cands < <(printf '%s\n' "${cands[@]}" | sort -rn)

snap="" feedpid=""
cleanup() {
    kill "$(cat "$feedpid" 2>/dev/null)" 2>/dev/null || true
    rm -f "$snap" "$feedpid"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
snap=$(mktemp) feedpid=$(mktemp)
{ git ls-files --recurse-submodules; git ls-files -o --exclude-standard
  if [[ -n $elf ]]; then echo "$elf"; fi; } |
    grep -v '^Design/' | sort -u |
    tar czf "$snap" --ignore-failed-read -T - 2>/dev/null

out=Build/sil-runs/$(date +%Y%m%d-%H%M%S)-$$
rc=3
for c in "${cands[@]}"; do
    host=${c#* }
    mkdir -p "$out"
    echo "remote: using $host, results -> $out" >&2
    # In the foreground, so Ctrl-C and a closed terminal reach ssh directly; that
    # alone ends the call on the server. A background pipeline would ignore SIGINT.
    set +e
    on "$host" "$cmd" "${args[@]}" < <(feed) | tar -xi -C "$out" 2>/dev/null
    rc=${PIPESTATUS[0]}
    set -e
    # Another caller took the last slot between the check above and now.
    (( rc == 3 )) || break
    echo "remote: $host filled up, trying the next server" >&2
done
(( rc != 3 )) || { echo "remote: every SIL server is full" >&2; exit 3; }

if [[ $cmd == build ]]; then
    echo "build log: $out/build/build.log"
    exit $(( rc != 0 ))
fi
status=0
summarize || status=1
echo "logs: $out"
if (( rc != 0 )); then
    echo "remote: the call ended early (exit $rc); flights missing above never reported" >&2
    status=1
fi
exit $status
