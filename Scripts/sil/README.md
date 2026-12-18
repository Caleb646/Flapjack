# Parallel Renode SIL on Linux servers

Runs SIL flights on Linux hosts with Docker, one container per flight. Each container has its
own network namespace, so every flight uses the normal ports (4000-4002, 4010-4012, V4's 4003 and 4013, 3456, and
3345 for the lock-step clock) with no renumbering, and removing the container takes Renode, the
bridge and anything they started down together. Inside the container everything still goes
through `board.py renode` and `board.py sim`.

| File | Role |
|---|---|
| `remote.sh` | Runs on your workstation. One call: snapshots this working tree, picks a server, streams the results back |
| `sil.sh` | Runs on the server, sent there by `remote.sh` with every call. Builds the snapshot, flies it, cleans up |
| `run-one.sh` | One flight inside one container: Renode in the background, bridge in the foreground |
| `Dockerfile` | Runtime only: Renode, the ARM toolchain, Python with the `[sim]` extras, cmake/make, all pinned |

## Running a call

```bash
bash Scripts/sil/remote.sh run hover yaw_step roll_pitch   # build, then one container per plan
bash Scripts/sil/remote.sh run -j 1 hover                  # at most one of this call's flights at a time
bash Scripts/sil/remote.sh run --elf Build/other.elf hover -- --rate 400
bash Scripts/sil/remote.sh build --log-level warn          # build only, non-default flags
bash Scripts/sil/remote.sh stop flapjack-sil-primary       # list that server's calls
bash Scripts/sil/remote.sh stop flapjack-sil-primary <id>  # stop one of them
```

A call snapshots tracked plus untracked, non-ignored files (uncommitted edits included,
`Design/` excluded), about 7 MB compressed. On the server it builds the firmware from clean with
the default flags (`-b flapjack-v1 -f r -D sim --single-core`), which takes seconds there, so it
never flies a stale ELF; `run -b flapjack-v4` builds and flies V4 instead;
`--elf` skips the build and adds that file to the snapshot. A plan is a name from
`Scripts/sim/plans/` or a path inside the repo. Arguments after `--` go to every bridge.

Each flight's results land in `Build/sil-runs/<stamp>/<nn>-<plan>/` here the moment it finishes:
`bridge.log`, `renode.log`, `run.log`, `exit_code`, and `report.json` for a phase-gated plan. The
build's logs land in `build/`. Nothing stays on the server. At the end it prints a summary:

```
run                        verdict                control rate
00-hover                   pass                   395 Hz
01-yaw_step                fail (exit 1)          400 Hz
```

The exit code is 0 only if every flight passed. Flights are lock-stepped to Renode's virtual
clock, so a busy host makes them slower, not wrong, and the control rate is the firmware's own.
A rate below 85% of nominal is then a firmware failure. `rig underdelivered` only appears for a
`-- --no-lockstep` run, and means the host could not keep up, so that run measured nothing.

## Servers

Servers are ssh aliases, `flapjack-sil-primary` and `flapjack-sil-secondary`
(`FLAPJACK_SIL_HOST` replaces the list). A call goes to the reachable server with the most free
flight slots and prints which. Put the addresses in `~/.ssh/config`, not in the repo:

```
Host flapjack-sil-primary
    HostName <server ip>
    User <user>
```

A server needs only Docker (with the user in the `docker` group), bash and `flock`. No checkout,
Python, toolchain or Renode on the host: `sil.sh` arrives with each call, and the image carries
the rest. The first call after a `Dockerfile` or `pyproject.toml` change builds the image, which
takes a few minutes. Images are tagged by a hash of those two files, so callers with different
versions never retag each other's.

`remote.sh` exits **3** when no server is reachable or every one is full, which is the cue to
fall back to a local `board.py renode` + `board.py sim` run. It never queues for a server.

## Sharing the servers

Every call is independent, so any number of callers (people, or several Claude sessions from
their own checkouts) can use the servers at once:

- **A call owns everything it creates.** Its snapshot lives in `~/.flapjack-sil/calls/<id>/`,
  and its containers carry the label `flapjack-sil.call=<id>`. Both go when the call ends, by
  `sil.sh`'s exit trap.
- **Slots are the only shared state.** A server runs at most `cores / 2` flights at once (8 on
  the primary, 2 on the secondary), across all callers. A number in `~/.flapjack-sil/slots`
  overrides that for one server. A flight starts only after a check under
  `~/.flapjack-sil/admit.lock` finds a free slot, so two callers cannot both take the last one.
  An admitted call's remaining flights wait for slots rather than fail. Each flight is capped at
  2 CPUs (`--cpus 2`) but not pinned to particular cores.
- **The build is not a flight.** It takes no slot and has no CPU cap, so `make -j` gets every
  core for its few seconds. Lock-stepped flights sharing those cores only slow down.

**Cleanup.** Ctrl-C on `remote.sh`, a dropped connection or a sleeping laptop all end the call on
the server within about 30 s. ssh runs `sil.sh` without a terminal, so a vanished caller sends it
no signal. Instead `remote.sh` sends a keepalive byte every 5 s for as long as the call runs, and
`sil.sh` ends the call when they stop arriving. Its trap then removes the call's containers and
snapshot. Flights not yet streamed back are lost. A `sil.sh` killed with `-9` skips its trap;
the next call on that server prunes anything older than a day, and `remote.sh stop HOST <id>`
removes it at once.

## Concurrency

Lock-step takes real time out of the control rate and the clock: a flight on a starved host
takes longer and still runs at exactly 400 Hz. Measured on the primary (16 vCPU), 23.6 s
`hover`, every flight compared line by line against a reference flight, with each flight pinned
to the cores listed:

| Sim-link terminal | Cores per flight | Flights at once | Wall per flight | Batch wall | Identical |
|---|---|---|---|---|---|
| Renode's stock terminal | 2 | 8 (full) | 22–29 s | 34 s | 2 of 8 |
| Renode's stock terminal | 1 | 16 (full) | 621–646 s | 652 s | 16 of 16 |
| `SyncSocketTerminal` | 2 | 8 (full) | 25–31 s | ~34 s | **8 of 8** |
| `SyncSocketTerminal` | 1 | 16 (full) | 28–42 s | **48 s** | **16 of 16** |

The sim link uses `Scripts/renode/SyncSocketTerminal.cs` instead of Renode's
`ServerSocketTerminal`. The stock terminal sends from a writer thread that busy-polls for 60 ms
after each byte. The FC transmits every step, so that thread never rested: it cost each flight
a core, and under full load it fell behind and broke exact repeatability. With the sync
terminal, flights repeat exactly at any load measured.

Both servers run the same image, so a flight's results do not depend on which one it ran on.

**Not exact as of `1bdb611`.** Identical `hover` flights read nav pos max error as either
0.56 or 0.57 m (7 of 23 read 0.57), at any load, on either server, and with the old pinned-core
scripts too. Every other line of the log matches. Treat a difference that small as noise until
the cause is found. That was measured on the old `hover`, which sat on its gear; the plan now
climbs to 5.4 m and reads 0.85 m, with every check line identical in the 3 flights so far.

A `-- --no-lockstep` run free-runs against wall-clock as all runs used to. It needs its cores to
itself: measured on a 4-vCPU VM (i7-7700K host), two at once held 379-398 Hz against 400
nominal. Slots are not pinned, so fly those with nothing else on the server.

## Gotchas

- **Renode must be 1.17.1 or later.** `flapjack_h7_cm7.repl` builds on
  `platforms/cpus/stm32h747.repl` and the upstream `dwt` declaration, and 1.16.1 has neither.
  The Dockerfile and `board.py install` (Windows) pin the same version; bump both together. The
  ARM toolchain is pinned the same way, in the Dockerfile and `board.py`'s `ARM_GNU_VERSION`.
- **A Renode that stops after `System bus created` has usually failed to load the platform.**
  That error goes only to the monitor socket. `run-one.sh` copies the monitor's contents into
  `renode.log` when Renode never opens its ports.
- **Do not probe a Renode UART port by connecting to it.** Each socket takes one client, so a
  probe takes the bridge's slot. `run-one.sh` counts listeners with `ss` instead.
- **Old layout.** `~/flapjack-sil` and `~/.flapjack-sil.lock` on a server are left over from the
  shared-mirror design and are no longer used.
