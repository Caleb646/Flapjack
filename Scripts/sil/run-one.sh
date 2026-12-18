#!/usr/bin/env bash
# One SIL flight inside a flapjack-sil container: Renode in the background, the
# bridge in the foreground, both through board.py on their default ports. The
# container's own network namespace is what keeps parallel runs apart, and its
# exit (docker run --init) is what reaps Renode.
#
#   run-one.sh OUT_DIR [board.py sim args...]     (FLAPJACK_ELF overrides the image,
#                                                  FLAPJACK_BOARD the board: flapjack-v1)
set -u
out=$1; shift
cd "$(dirname "$0")/../.."

# Renode and the bridge must agree on the clock: a lock-step Renode waits paused
# for a bridge that never steps it, and the FC never boots.
clock=lockstep ports='3345|4000|4001|4002|4010|4011|4012' nports=7
for a in "$@"; do
    [ "$a" = --no-lockstep ] && clock=no-lockstep ports='4000|4001|4002|4010|4011|4012' nports=6
done
board=${FLAPJACK_BOARD:-flapjack-v1}
# V4's INA226 opens a fourth sample socket, and USART6 (the second gcs link) is on 4003.
[ "$board" = flapjack-v4 ] && ports="$ports|4003|4013" nports=$((nports + 2))

python3 Scripts/board.py renode -b "$board" --$clock --led-log "$out/leds.csv" ${FLAPJACK_ELF:+--elf "$FLAPJACK_ELF"} \
    >"$out/renode.log" 2>&1 &
renode=$!

# Count listeners rather than connecting: each Renode socket takes one client,
# so a probe connection would steal the bridge's. 3345 is the External Control
# server the lock-stepped bridge steps Renode through.
for _ in $(seq 120); do
    up=$(ss -Hltn | awk '{print $4}' | grep -cE ":($ports)$")
    [ "$up" -ge "$nports" ] && break
    kill -0 "$renode" 2>/dev/null || { echo "renode exited early, see $out/renode.log" >&2; exit 2; }
    sleep 0.5
done
if [ "$up" -lt "$nports" ]; then
    # A failed LoadPlatformDescription reports to the monitor socket only; on the
    # console Renode just stops after "System bus created".
    { echo "--- monitor (port 3456) ---"
      timeout 3 cat </dev/tcp/127.0.0.1/3456 | tr -cd '[:print:]\n'; } >>"$out/renode.log" 2>&1
    echo "renode opened $up/$nports ports in 60 s, see $out/renode.log" >&2
    exit 2
fi

exec python3 Scripts/board.py sim --board "$board" --led-log "$out/leds.csv" --gate-report "$out/report.json" "$@" >"$out/bridge.log" 2>&1
