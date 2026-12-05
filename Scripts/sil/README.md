# Parallel Renode SIL on a Linux server

Runs several SIL flights at once on any Linux host with Docker, one container per flight.
Each container has its own network namespace, so every flight uses the normal ports
(4000-4002, 4010-4012, 3456, and 3345 for the lock-step clock) with no renumbering, and `docker rm -f` takes Renode, the bridge
and anything they started down together. Inside the container everything still goes through
`board.py renode` and `board.py sim`.

| File | Role |
|---|---|
| `Dockerfile` | Runtime only: Renode (pinned), Python with the `[sim]` extras, cmake/make. The repo is bind-mounted, so it is rebuilt only when Renode or `pyproject.toml` changes |
| `sil.sh` | Runs on the server: `build`, `run`, `stop` |
| `run-one.sh` | One flight inside one container: Renode in the background, bridge in the foreground |
| `remote.sh` | Runs on your workstation: mirrors this working tree to the server, then runs `sil.sh` there |

## On the server

Needs only Docker (with the user in the `docker` group), git and bash. No Python, toolchain or
Renode on the host.

```bash
bash Scripts/sil/sil.sh run hover yaw_step roll_pitch # builds the firmware, then flies
bash Scripts/sil/sil.sh build --log-level warn        # non-default build flags
bash Scripts/sil/sil.sh run -j 1 hover               # one at a time
bash Scripts/sil/sil.sh run --elf Build/other.elf hover -- --rate 400
bash Scripts/sil/sil.sh stop                         # kill every SIL container
```

`run` always rebuilds first with the default flags (`-b flapjack-v1 -f r -D sim --single-core`;
incremental, seconds when nothing changed) so it never flies a stale ELF; `--elf` skips that.
`build` passes its arguments to `board.py build`. Both run `board.py install` first if `Tools/`
has no toolchain, which on a fresh server is a ~5 minute download. A plan is a name
from `Scripts/sim/plans/` or a path inside the repo. Arguments after `--` go to every bridge.

Each run writes `Build/sil-runs/<stamp>/<nn>-<plan>/` holding `bridge.log`, `renode.log`,
`report.json` (the gate report) and `run.log`, and prints a summary:

```
run                        verdict                control rate
00-hover                   pass                   395 Hz
01-yaw_step                rig underdelivered     310 Hz
```

The exit code is 0 only if every flight passed. Flights are lock-stepped to Renode's virtual
clock, so a busy host makes them slower, not wrong, and the control rate is the firmware's own.
A rate below 85% of nominal is then a firmware failure. `rig underdelivered` only appears for a
`-- --no-lockstep` run, and means the host could not keep up, so that run measured nothing.

## From a workstation

`remote.sh` takes the same arguments as `sil.sh`. It copies tracked plus untracked,
non-ignored files (uncommitted edits included, `Design/` excluded) into `~/flapjack-sil` on a
server, then runs there:

```bash
bash Scripts/sil/remote.sh run hover yaw_step
FLAPJACK_SIL_HOST=flapjack-sil-secondary bash Scripts/sil/remote.sh stop
```

Servers are ssh aliases tried in order, `flapjack-sil-primary` then `flapjack-sil-secondary`
(`FLAPJACK_SIL_HOST` replaces the list; `FLAPJACK_SIL_DIR` the remote directory). It uses the
first that is reachable and not busy, waits for the first reachable one if all are busy, and
prints which it chose. Put the addresses in `~/.ssh/config`, not in the repo:

```
Host flapjack-sil-primary
    HostName <server ip>
    User <user>
```

`remote.sh` exits **3** when no server is reachable, which is the cue to fall back to a local
`board.py renode` + `board.py sim` run.

Sync and run happen under `~/.flapjack-sil.lock` on the server, so two callers never sync over
each other's running flights or pin the same cores. `stop` skips the lock (it has to reach
flights that hold it) and acts on the first reachable server unless `FLAPJACK_SIL_HOST` names
one. Running `sil.sh` directly on a server does not take the lock.

The mirror is emptied before each sync, except `Build/` and `Tools/`, so a file you deleted
locally does not linger and still get compiled. It refuses to wipe a directory that lacks the
`.flapjack-sil-mirror` marker it creates.

## Concurrency

Lock-step takes real time out of the control rate and the clock: a flight on a starved host
takes longer and still runs at exactly 400 Hz. Each flight is pinned to `CPUS_PER_RUN` cores of
its own (default 2), and `-j` defaults to `nproc / CPUS_PER_RUN`. `sil.sh` refuses a `-j` that
would share cores. `remote.sh` forwards `CPUS_PER_RUN`.

Measured on the primary (16 vCPU), 23.6 s `hover`, every flight compared line by line against a
reference flight:

| Sim-link terminal | `CPUS_PER_RUN` | Flights at once | Wall per flight | Batch wall | Identical |
|---|---|---|---|---|---|
| Renode's stock terminal | 2 | 8 (full) | 22–29 s | 34 s | 2 of 8 |
| Renode's stock terminal | 1 | 16 (full) | 621–646 s | 652 s | 16 of 16 |
| `SyncSocketTerminal` | 2 | 8 (full) | 25–31 s | ~34 s | **8 of 8** |
| `SyncSocketTerminal` | 1 | 16 (full) | 28–42 s | **48 s** | **16 of 16** |

The sim link now uses `Scripts/renode/SyncSocketTerminal.cs` instead of Renode's
`ServerSocketTerminal`. The stock terminal sends from a writer thread that busy-polls for 60 ms
after each byte. The FC transmits every step, so that thread never rested: it cost each flight
a core, and under full load it fell behind and broke exact repeatability.
With the sync terminal, flights repeat exactly at any load measured, and `CPUS_PER_RUN=1` gives
~1.4× the throughput of the default 2 (16 flights in 48 s, against 8 in ~34 s).

A `-- --no-lockstep` run free-runs against wall-clock as all runs used to. It needs those whole
cores: measured on a 4-vCPU VM (i7-7700K host), two at once held 379-398 Hz against 400 nominal.

## Gotchas

- **Renode must be 1.17.1 or later.** `flapjack_h7_cm7.repl` builds on
  `platforms/cpus/stm32h747.repl` and the upstream `dwt` declaration, and 1.16.1 has neither.
  The Dockerfile and `board.py install` (Windows) pin the same version; bump both together.
- **A Renode that stops after `System bus created` has usually failed to load the platform.**
  That error goes only to the monitor socket. `run-one.sh` copies the monitor's contents into
  `renode.log` when Renode never opens its ports.
- **Do not probe a Renode UART port by connecting to it.** Each socket takes one client, so a
  probe takes the bridge's slot. `run-one.sh` counts listeners with `ss` instead.
- **Rigs may not read identically.** On commit `8f5c48d` the 4-vCPU server
  measured nav horizontal position error at 3.6-4.0 m on `hover` (7 runs), against 2.4-2.8 m on
  a Windows laptop. That gate measured the noise of whichever fix nav adopted first
  (`KnownIssues.md` §3.16), so the gap may have been timing rather than the rig. It has not been
  re-measured on the laptop since the fix. Treat a gate within about 1 m of its limit as
  unresolved on either rig.
