#!/usr/bin/env bash
# Run sil.sh on a SIL server against THIS working tree, uncommitted edits
# included. Works from Git Bash on Windows or from any Linux box.
#
#   bash Scripts/sil/remote.sh run hover yaw_step roll_pitch
#   bash Scripts/sil/remote.sh build [board.py build args]
#   FLAPJACK_SIL_HOST=flapjack-sil-secondary bash Scripts/sil/remote.sh stop
#   CPUS_PER_RUN=1 bash Scripts/sil/remote.sh run hover    (forwarded to sil.sh)
#
# Servers are ssh aliases, tried in order (FLAPJACK_SIL_HOST overrides the list),
# so no address lives in the repo. The first one that is reachable and not busy
# with another caller wins; if every reachable one is busy, it waits for the
# first. Exits 3 when none can be reached, which is the caller's cue to fall back
# to a local `board.py renode`.
set -euo pipefail

HOSTS=${FLAPJACK_SIL_HOST:-flapjack-sil-primary flapjack-sil-secondary}
DIR=${FLAPJACK_SIL_DIR:-flapjack-sil}
MARK=.flapjack-sil-mirror
# One caller per server at a time: a second sync would wipe the mirror under the
# first caller's running flights, and both would pin the same cores.
LOCK=.flapjack-sil.lock
cd "$(dirname "$0")/../.."

up=()
for h in $HOSTS; do
    ssh -o BatchMode=yes -o ConnectTimeout=5 "$h" true 2>/dev/null && up+=("$h")
done
(( ${#up[@]} )) || { echo "remote: no SIL server reachable (tried: $HOSTS)" >&2; exit 3; }

# stop has to reach flights that are holding the lock, so it skips both the lock
# and the sync. It acts on the first reachable server; name the one a run printed.
if [[ ${1:-} == stop ]]; then
    echo "remote: stopping flights on ${up[0]}"
    exec ssh "${up[0]}" "cd '$DIR' && bash Scripts/sil/sil.sh stop"
fi

host=
for h in "${up[@]}"; do
    ssh "$h" "flock -n ~/$LOCK true" && { host=$h; break; }
done
if [[ -z $host ]]; then
    host=${up[0]}
    echo "remote: every server is busy, waiting for $host"
fi
echo "remote: using $host"

# The mirror is emptied before every sync, except Build/ (incremental builds)
# and Tools/ (the toolchain), so a file deleted here cannot linger and still get
# compiled there. tar keeps the original mtimes, so make still sees unchanged
# sources as up to date. The marker stops the wipe from ever running in a
# directory this script did not create. Sync and run share one ssh session so the
# lock covers both.
{ git ls-files --recurse-submodules; git ls-files -o --exclude-standard; } |
    grep -v '^Design/' | sort -u |
    tar czf - --ignore-failed-read -T - 2>/dev/null |
    ssh "$host" "set -e
        exec 9>~/$LOCK
        flock 9
        mkdir -p '$DIR' && cd '$DIR'
        if [ -n \"\$(ls -A)\" ] && [ ! -e $MARK ]; then
            echo 'remote: ~/$DIR exists and is not a mirror, refusing to wipe it' >&2; exit 4
        fi
        find . -mindepth 1 -maxdepth 1 ! -name Build ! -name Tools ! -name $MARK -exec rm -rf {} +
        touch $MARK
        tar xzf -
        CPUS_PER_RUN=$(printf '%q' "${CPUS_PER_RUN:-}") bash Scripts/sil/sil.sh $(printf '%q ' "$@")"
