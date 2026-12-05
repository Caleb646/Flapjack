# Flapjack — Lock-stepping Renode and the bridge

**Status: §4 is implemented** (`Scripts/link/renode_ec.py`, `board.py renode --lockstep`,
`bridge.py --lockstep`, both on by default for SIL runs), and so is §5.1's ack barrier on the
sample sockets. Two identical flights on one rig now produce identical logs (§9). §6 is not built.
§3 below is the research measurement; the flight numbers are in §9.

This doc is about the SIL losing sync with
real time. When Renode can't keep up with wall-clock, the bridge keeps streaming sensors at
wall-clock rate anyway, so the FC sees the wrong sample rate and the run measures nothing. This
doc covers what it would take to make Renode and the JSBSim bridge share one clock, so that a slow
host makes a run take longer but never makes it wrong.

**Short answer: it's cheap.** Renode 1.17.1, the version already pinned, ships an External Control
server with a `RunFor(ns)` command. The bridge can drive it from about 60 lines of plain Python,
with no C library and no firmware change. On this laptop a step costs **~0.2–0.5 ms** on top of
emulation. A probe against the real `cm7.elf` showed that each IMU sample was consumed in the step
it was pushed for (1593 of 1593), and that every byte of FC output was on the socket by the time
`RunFor` returned (0 late bytes in 1600 steps).

Verified against Renode 1.17.1 (`Tools/renode/`) and the Release single-core build. The probe
scripts are described in §3.

---

## 1. Why it falls out of sync today

There are **three clocks**, and nothing ties them together:

| Clock | Who keeps it | What it does under load |
|---|---|---|
| Renode virtual time | Renode | Capped at wall-clock by default. Falls *below* it when the host can't emulate fast enough (0.78× on this laptop before `97a333e`) |
| Bridge `sim_t` | `tick * dt` in `bridge.py` | The bridge sleeps to wall-clock, and when it falls behind it **resyncs by dropping ticks** (`next_tick = time.perf_counter()`), so it slips too, independently of Renode |
| Wall-clock | `time.perf_counter()` | Mag, baro, GPS and CRSF are scheduled off `now`, as are `--arm-delay`, `--pid-delay`, `--rc-stop` and `--gps-stop` |

When Renode runs at 0.78× real time, the FC still gets 400 samples per *wall* second. That's
~510 per *virtual* second, and `97a333e` measured `hz imu` at ~590. The control loop is then
running at a rate the firmware never runs on hardware. The `rig underdelivered` gate and per-run
core pinning in `Scripts/sil/` exist only to detect and avoid this.

The fixes in `97a333e` (WFI idle hook, 64 MIPS, Release build) bought headroom, not a guarantee.
Any host that is slower or busier puts the problem back.

`SilResearch.md` §3 says "lock-step bridging is not needed for correctness", and §7 says it buys
only reproducibility. Both were written from a measurement where Renode happened to keep up. The
0.78× finding contradicts them, and they should be revised when this lands.

## 2. The mechanism: External Control `RunFor`

Lock-step means **Renode's virtual time is the only clock**. Each tick, the bridge does the
following:

1. Writes the inputs due at `sim_t`.
2. Tells Renode to run exactly `dt` and waits for it to finish.
3. Reads everything the FC sent during that `dt`.
4. Steps JSBSim by the same `dt`.

Renode stays paused between steps, so neither side can get ahead. A slow host only stretches the
wall duration of each step.

### 2.1 The server

`emulation CreateExternalControlServer "<name>" <port>` is a Monitor command in the shipped
Renode. Examples are in `Tools/renode/tools/external_control_client/`, and the server source is in
`Research/renode/src/Renode/Network/ExternalControl/`. The protocol is small enough to speak
directly from Python:

```
envelope : <u16 id | 0x8000 (client-initiated)> <u32 payload size>
payload  : <u16 command> <u8 type: 0 = request, 2 = success, 3 = invalid, 4 = error> <data>

CHECK_VERSION = 0   data: u32 0           (must come first)
RUN_FOR       = 1   data: u64 nanoseconds (returns when the run ends, paused)
GET_TIME      = 2   reply data: u64 virtual time
```

`RUN_FOR` calls `Emulation.RunFor(interval)` and replies when the run ends. Per `renode_api.h`,
the run "ends at a synchronization point", so every callback for a change made during the run has
finished before the reply arrives. One connection per server, and one `RunFor` in flight at a time.

### 2.2 `AdvanceImmediately` must be on

By default Renode "slows down the execution of instructions whenever it detects virtual time passes
faster than real time" (Renode docs, *Time framework*). `RunFor` alone is therefore still capped at
1×: measured **0.94×** with 2.5 ms steps. Running
`emulation SetGlobalAdvanceImmediately true` removes the cap. Time the CPU spends in WFI is then
skipped instead of waited out, and the emulation runs as fast as the host allows. The bridge is
then the only thing that paces anything.

## 3. Measurements

How these were measured: `board.py renode` booted the Release single-core ELF. The probe paused it
over the monitor, attached an External Control server, and stepped it from Python. The FC wasn't
armed and JSBSim wasn't running, so the CPU was mostly idle. These numbers are **overhead**, not a
loaded flight. The probe scripts were `runfor_probe.py` and `io_probe.py`, kept in the session
scratchpad rather than the repo.

**Cost per step:**

| Mode | Step | Virtual | Wall | virt:wall | Mean / step | Worst |
|---|---|---|---|---|---|---|
| Real-time cap on | 2.5 ms × 400 | 1.000 s | 1.069 s | 0.94× | 2672 µs | 19.3 ms |
| `AdvanceImmediately` | 2.5 ms × 800 | 2.000 s | 0.413 s | 4.85× | 516 µs | 15.8 ms |
| `AdvanceImmediately` | 10 ms × 200 | 2.000 s | 0.300 s | 6.67× | 1499 µs | 18.2 ms |
| `AdvanceImmediately` | 0.5 ms × 800 | 0.400 s | 0.176 s | 2.27× | 220 µs | 1.1 ms |

- **Virtual time advances exactly**: 400 × 2.5 ms gave 1.000 s.
- **Fixed cost is ~200 µs per `RunFor`** (TCP round trip, a thread start in `RunFor.Invoke`, and
  Renode's own start/pause). At 400 Hz that's ~8% of a 2.5 ms step.
- **Worst-case steps of 15–19 ms** come from host stalls (GC, scheduling). In free-run mode those
  are exactly the stalls that corrupt a run. In lock-step they only cost wall time.

**I/O while stepping** (1600 steps of 2.5 ms, one IMU sample pushed before each step):

| Check | Result |
|---|---|
| FC output on the socket when `RunFor` returns | 11,692 bytes on time, **0 late** (read again after 3 ms while paused) |
| IMU samples consumed in the step they were pushed for | `Telemetry.imu_count` advanced **1593 over 1593 steps** |

So in practice the existing sockets already behave in lock-step: inputs written while paused land
at the start of the next step, and outputs are flushed before the step reports done. §5.1 covers
why "in practice" is not quite "guaranteed".

What a loaded flight costs: the overhead adds to emulation time and doesn't replace it. Free-run on
this laptop holds 1.000× with the WFI build, so expect lock-step to land somewhere near 0.9–3×
depending on how busy the FC is. Measure it once it's built. **Correctness no longer depends on
that number.**

## 4. What has to change

No firmware changes. Everything is in `Scripts/`.

| Where | Change |
|---|---|
| New `Scripts/link/renode_ec.py` | The client: connect, `CHECK_VERSION`, `run_for(ns)`, `now()`. ~60 lines; the probe is a working prototype |
| `board.py renode` | `--lockstep`: replace the trailing `start` with `emulation SetGlobalAdvanceImmediately true` and `emulation CreateExternalControlServer "sil" <port>` (new `--ec-port`, e.g. 3345). Renode then waits paused for the bridge |
| `bridge.py` main loop | `--lockstep`: replace the sleep/resync at the bottom with `ec.run_for(dt)`, and drain the sim link *after* it, so a step's actuator output is read in the same iteration |
| `bridge.py` schedules | Every `now`-based schedule moves to `sim_t`: `next_mag`, `next_baro`, `next_gps`, `next_rc`, `--arm-delay`, `--pid-delay`, `--rc-stop`, `--gps-stop`, the dry-run baro sweep. This is required in lock-step and harmless in free-run |
| `bridge.py` GUI feed | Stays on wall-clock, which is right for a viewer. Add an optional `--realtime` that sleeps so the run never goes *faster* than 1×, for a human watching the GUI or flying sticks |
| `_Checks` rate gate | Already divides by `sim_t`. In lock-step `sim_t` *is* Renode time, so `achieved` becomes the firmware's true control rate. A shortfall then means the FC is overloaded at 64 MIPS, a real firmware finding, so reword `rig underdelivered` for lock-step runs |
| `Scripts/sil/` | Core pinning and `-j ≤ nproc/2` become throughput settings, not validity settings. Add the EC port to `run-one.sh`'s listener check and to the port-hygiene list in the skill |
| Docs | `SilResearch.md` §3/§7, `KnownIssues.md` §4.13, the flapjack-tooling skill |

**Keep free-run.** A real board on `--port COMx` is real silicon and can't be paused, so lock-step
is SIL-only. A good default: turn it on when the sim link is a `socket://` URL and an EC port
answers.

**Ordering and latency.** The sample for step *k* is pushed, Renode runs *k*, and the FC's
`MotorCmd` for that sample arrives within the step: IMU drdy → task → control → UART, and Renode's
UARTs aren't baud-paced. JSBSim applies it on step *k+1*. That's a **fixed one-tick transport delay
(2.5 ms)**. On hardware the delay is shorter and variable. A fixed delay is better for regression
work, and it should be written down next to the gains.

## 5. Determinism: what lock-step does and does not give you

### 5.1 One residual race

Samples and UART bytes travel on their own sockets, separate from the `RunFor` connection. A pushed
sample becomes visible when Renode's receive thread reads it. The model then raises its IRQ
through `HandleTimeDomainEvent(..., EmulationManager.ExternalWorld)`, which takes effect at the next
sync point. Normally that's the start of the next step, which is what the probe saw 1593 times out
of 1593. If the host stalls the receive thread past the `RunFor` request, the IRQ lands at a
later sync point within that step. You get the same step but a different instant, so the
**trajectory can differ slightly between runs, but nothing desyncs**.

Closing the race is cheap for the three sensor sockets: `SamplePushListener` writes one ack byte
back after it publishes a sample, and the bridge waits for the acks before `RunFor`. That's ~10
lines of C#, ~10 lines of Python, and about 50 µs per socket per step. The CRSF and NMEA
UARTs use Renode's stock `ServerSocketTerminal`, which can't ack. They run at 50 Hz and 10 Hz, so
either accept the race there or see §6.

### 5.2 Bit-exact runs become plausible

`SilResearch.md` §7 and `KnownIssues.md` §4.13 budget "±1 RC frame of jitter" because
`Rx_Task`/`Rc_Task`/`SimTelemetry_Task` wake on virtual-time `vTaskDelay` while the bridge sends on
wall-clock. In lock-step both sides share virtual time, so that argument goes away. The remaining
sources of run-to-run difference are:

- The race in §5.1.
- The noise in JSBSim's sensor error models (KnownIssues §3.13), which needs a fixed seed. JSBSim
  has a random-seed property; check its name in 1.3.1 before relying on it.
- GUI stick input, which is wall-clock by nature and only matters when someone is flying.

Renode with a single CPU is deterministic for identical inputs at identical virtual times, but
that wasn't tested here. The test: fly `hover` twice in lock-step and diff the gate traces. If
they match, the golden-trajectory gate (§4.13) is unblocked.

## 6. The heavier option, only if needed

An in-process C# "SIL hub", loaded with `include` like the sensor models:

- One socket instead of six.
- One frame per step carrying the IMU, mag and baro samples plus any CRSF and NMEA bytes.
- It injects all of them on the time domain at exact timestamps.
- It returns the step's `usart1` bytes together with the step-done reply.
- It blocks the emulation thread at a periodic clock entry instead of using `RunFor`, so there's
  no per-step start/pause.

This removes the §5.1 race on every wire and most of the ~200 µs overhead. It costs ~300–400 lines
of C#, and the bridge's I/O would have to be rewritten around it. Renode's own co-simulation
plugins (SystemC, Verilator) also block the emulation thread on socket I/O, so the pattern is
established, but this design hasn't been built or measured.

**Don't do this first.** Build §4 and measure the run-to-run spread. Reach for this only if the
UART race turns out to matter, or if 400 Hz overhead becomes the limit.

## 7. Effort

| Piece | Size |
|---|---|
| EC client + `board.py --lockstep` + bridge loop and `sim_t` schedules | ~1–2 days, ~150 changed lines |
| Ack barrier on the sample sockets (§5.1) | ~half a day |
| Repeatability check: two `hover` runs, diff traces | an hour once the above lands |
| `sil/` and doc updates | ~half a day |
| SIL hub (§6), if ever | ~3–5 days |

## 8. Open

- **Lock-step overhead under a loaded, armed flight** wasn't measured. The probe's FC was idle.
- **Renode's default global quantum** isn't documented, and it wasn't read out here. It doesn't
  affect step exactness (virtual time came out exact), but it sets where a late input from §5.1 can
  land.
- **The probe's outlier steps (15–19 ms)** weren't investigated. They're harmless in lock-step,
  but if they're GC pauses in Renode they also hit free-run flights today, which may explain some
  `rig underdelivered` verdicts.

## 9. Results after implementation (2026-12-05, `flapjack-sil-primary`)

All flights ran on the primary server (16 vCPU, 2 cores pinned per flight), Release single-core
build, plans `hover`, `yaw_step` and `roll_pitch`:

| Check | Lock-step | Free-run (`--no-lockstep`) |
|---|---|---|
| Control rate over the armed window | 399–400 Hz, every flight | 406 Hz |
| Arming time | 3.6 s sim, every flight | 3.3 s |
| Wall time for a 23.6 s `hover` | ~18 s (faster than real time) | ~27 s |
| Gate failures | nav pos 3.60–3.67 m, one GPS echo mismatch | nav pos 3.76 m |

Both gate failures are already present in today's free-run flights on this server (nav position
3.7–3.9 m is the server offset noted in `Scripts/sil/README.md`; the 1-in-~460 GPS mismatch shows
up intermittently in free-run too). Neither is caused by lock-step. Under lock-step the GPS
mismatch reproduced on every flight, which makes it easier to chase.

**The rate gate needed one fix.** It used to time the actuator frames from tick 0. In free-run
the bridge only starts after the FC has booted, so that was nearly harmless. In lock-step the
boot and the attitude settle happen inside the bridge's clock, so a loop running at exactly
400 Hz read 339 Hz. `_Checks` now opens the window at arming, since `Control_Task` writes no
outputs before that.

**Without the ack barrier, close to repeatable but not exact.** Two `hover` flights in parallel
matched on arming time, GPS counts and nav position error, but differed on actuator frames (7983
against 8002) and baro echoes (1165 against 1168). Fewer than 8000 frames means a few control
iterations were lost. That fits §5.1: a sample that lands a sync point late can share a step with
the next one, and the part keeps only the newest.

**With the ack barrier, repeatable.** `SamplePushListener` now answers every sample with one byte
(0x06), sent after the model has queued its data-ready edge. A lock-stepped bridge waits for the
acks before each `RunFor`, and a free-running bridge throws them away. Afterwards, two `hover`
flights flown in parallel produced **identical logs**: 0 of 262 lines differ, leaving out the
`[FC]` lines the bridge prints on a wall-clock throttle. Both had 8002 actuator frames, the same
baro and GPS echo counts, and the same nav errors to the centimetre. The per-step cost of the acks
didn't show up in wall time.

Two things turned out not to matter on this run:
- **JSBSim's sensor noise** didn't need a seed. Its generator produced the same sequence in both
  flights.
- **The CRSF and NMEA UARTs**, which can't ack, didn't break repeatability. That is an
  observation from one pair of flights, not a guarantee.

Repeatability was only checked within one rig. Between the laptop and the server, host floating
point in JSBSim may still differ (`Scripts/sil/README.md` records the two rigs disagreeing).

### 9.1 Under load: the UART writer thread

Hovers flown at the same time on the primary (16 vCPU), each compared line by line against one
reference hover:

| Load | Wall per flight | Identical to reference |
|---|---|---|
| 3 flights × 2 cores | ~18 s | 2 of 2 hovers |
| 8 flights × 2 cores (every core used) | 22–29 s | **2 of 8** |
| 16 flights × 1 core (every core used) | 621–646 s | 16 of 16 |

Every flight ran at exactly 400 Hz with 8002 actuator frames. The differing flights were off by at
most 1 cm of nav error and 0.01 m/s of climb rate. In their logs, some FC lines kept a trailing
`\r`, which the bridge strips only from the last line of each read. That shows the FC's output had
been split across ticks differently, i.e. **part of a step's output reached the socket after
`RunFor` returned**. The research probe in §3 saw no late bytes, but it ran on an idle host.

**Root cause.** `ServerSocketTerminal.WriteChar` doesn't write to the socket. It queues the byte
(`SocketServerProvider.SendByte`), and a writer thread sends it. After each wake, that thread
busy-polls the queue for `MaxReadThreadPoolingTimeMs` = 60 ms, "to assert we have the lowest
possible latency" (`Utilities/SocketServerProvider.cs`). The FC transmits on USART1 every 2.5 ms
step, so the thread spins without pause. This one thread explains both results:

- **Slowdown at one core.** Renode's emulation thread, the spinning writer and the bridge share a
  single core, so every handoff waits for the scheduler: 67 ms per 2.5 ms step.
- **Lost repeatability at full load.** With every core in use, the writer sometimes hasn't
  flushed a step's bytes when `RunFor` returns. The bridge then applies those actuator frames one
  tick late.

**Fix, built: `Scripts/renode/SyncSocketTerminal.cs`.** It's a `BackendTerminal` that writes
each byte to the socket inside `WriteChar`, which the UART calls on the emulation thread. There's
no queue and no writer thread. Inbound bytes (the bridge's shell commands) still go through
`CallCharReceived`. `board.py renode` creates it for the sim link with
`emulation CreateSyncSocketTerminal`. RC and GPS keep the stock terminal, because the FC transmits
on them only in one-off bursts. Same server, same plan:

| Sim-link terminal | Load | Wall per flight | Batch | Identical |
|---|---|---|---|---|
| stock | 8 × 2 cores | 22–29 s | 34 s | 2 of 8 |
| stock | 16 × 1 core | 621–646 s | 652 s | 16 of 16 |
| sync | 8 × 2 cores | 25–31 s | ~34 s | **8 of 8** |
| sync | 16 × 1 core | 28–42 s | **48 s** | **16 of 16** |

Flights now repeat exactly at full load, and one core per flight became the faster setting:
~3 s of batch time per flight, against ~4.25 s at two cores. The cost is back-pressure. A
client that stays connected but stops reading eventually stalls the emulation, where the stock
terminal would have queued without bound.
