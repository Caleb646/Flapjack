# Flapjack JSBSim HIL Simulator

Hardware-in-the-loop sim for the tilt-rotor. The firmware runs on the real
STM32H745 **or on an emulated CM7 under Renode** (see [SIL mode](#sil-mode-no-board-required)
below); this PC tool runs **JSBSim** and exchanges data with it over the (now
binary) debug UART:

```
 PC: JSBSim + bridge.py  ◄──ServoCmd/MotorCmd────  FC (sim driver profile)
                         ◄──Attitude...Health────  (telemetry, every build: validation + sensor loopback)

                         ──CRSF 0x16────────────►  FC RX UART  (USART3)
                         ──UBX NAV-PVT──────────►  FC GPS UART (USART2)

                         ──accel, gyro──────────►  emulated BMI323  (tcp 4010) ─► SPI1
                         ──field────────────────►  emulated MMC5983 (tcp 4011) ─┐
                         ──Pa, degC─────────────►  emulated BMP390  (tcp 4012) ─┴► SPI5
```

**Nothing reaches the FC pre-decoded.** RC and GPS go down separate wires as real
CRSF and real UBX, exactly as the parts would drive them, so a SIL run exercises
the UART ISRs, the deframing, the checksums and the parsers. There used to be an
`RcInput` sim-link message that wrote `g_Rx.channels` directly; it bypassed all
of that and has been removed.

The three **sensors** follow the same principle one level down. A register read
is not a byte protocol, but it is still a path with a chip select, a dummy byte,
an address auto-increment and a data-ready bit to get wrong — so rather than
inject decoded values at the driver, the bridge pushes physical quantities into
emulated parts and the firmware reads them back through its real `bmi323`,
`mmc5983` and `bmp390` drivers over emulated SPI. That put five firmware defects
on the record for the IMU alone, and for the baro it
puts the 21-byte calibration decode and the compensation polynomial on the
critical path.

**Frame ids 1 (`SensorData`), 2 (`RcInput`), 5 (`Telemetry`) and 7 (`BaroData`)
are retired — do not reuse them.** The sim link is FC→PC only now, apart from the shell.

- **PC → FC:** IMU (accel m/s², gyro deg/s) and mag (**gauss**) pushed at 400 Hz,
  baro (Pa, °C) at 50 Hz, each into its own emulated part; RC channels as CRSF
  `0x16` frames on the RX UART; GPS as one UBX `NAV-PVT` per fix, 10 Hz, on the GPS UART.
- **FC → PC:** per-servo tilt **angle** (rad) and per-motor **throttle** (0–1),
  plus the gcs's telemetry messages, ids 16-27 (`Attitude` to `MagRaw`; rates in
  `Firmware/CLAUDE.md`, "Telemetry"), which carry the baro/GPS **loopback**
  described below. The run ends with their bytes/s on the wire, per message and in
  total. `--stream NAME:HZ[:AXIS]` sets one message's rate once the FC is up
  (`--stream RateLoop:100:pitch`; the axis is `RateLoop`'s, roll by default), and
  `--capture FILE` saves every byte the FC sends on the sim link.

Mag is pushed in gauss, not as a unit vector, because the MMC5983 has a real
±8 G full scale - a unit vector would assert that Earth's field saturates the
part. The firmware publishes it in µT. Nothing downstream depends on the magnitude
(Madgwick renormalises), but the scale is now a testable property rather than an
assumption.

The field is also distorted on the way out by a fixed airframe hard/soft-iron
model (`MAG_HARD_IRON_G` / `MAG_SOFT_IRON`), whose exact inverse the sim build
carries as its calibration, so the SIL flies the calibrated path. `--tumble 60`
sweeps the synthesized attitude through every orientation before arming, which,
with `--stream MagRaw:25 --capture FILE`, gives `board.py magcal FILE` a capture
with a known answer. The nav-vs-truth checks see that sweep too, and the FC never
arms, so a tumble run's verdict says nothing about the plan.

### The sensor loopback

`Baro` and `GpsFix` echo back the pressure and fix the firmware decoded, one frame
per publish, read
from the **umsg topics** rather than from the sim link's own decode slots. The
bridge asserts every echo matches something it actually sent:

- **baro: bit-exact.** Both hops are IEEE 754 binary32, so a correct chain
  reproduces the sent value exactly — no tolerance, and under `--dry-run` the
  pressure is *swept* so a latched or stale value cannot pass by accident.
- **GPS: to the wire's own resolution.** NAV-PVT carries the coordinate as an
  integer number of 1e-7 degrees (~1.1 cm), so the check compares against that
  rounded value. The tolerance is tight enough that narrowing the chain back to
  `float` (~2.2e-6 deg at mid latitudes) fails.

This covers the whole chain — wire, driver, device, umsg publish — in one
comparison. It is specifically the check that catches a parser which succeeds
while discarding its result, which is exactly what `Gps_Update_` used to do.

Timing is **free-running real-time**: sensors stream at a fixed rate and JSBSim
is stepped to wall-clock; the FC consumes the latest sample and replies async.

## 1. Install

From the repo root (installs JSBSim + the shared base deps):

```
pip install -e ".[sim]"
```

The Python proto stub lives at `Scripts/proto/sim_pb2.py` and is regenerated
(alongside the firmware's nanopb `Firmware/msgs/proto/sim.pb.{c,h}`) by:

```
python Scripts/board.py gen
```

(`build -b flapjack-v1 -D sim -f g` regenerates the same as part of a full build.)
`sim.proto` is the **single source of truth** for both.

## 2. Build + flash the HIL firmware

Configure the firmware with the `sim` driver profile (selects the sim backends
for imu/mag/baro/servo/motor and defines `SIM_HIL`):

```
python Scripts/board.py build -b flapjack-v1 -D sim
```

In this build the shared UART (UART_1, `GCS_BAUD_RATE` = 460800) carries the sim
frames, the telemetry and the log lines, every one a frame; the shell shares it too, as
frame id 6. Each log line is a `Log` record (frame id 7), and `bridge.py` prints it to
stdout as one line, `[INFO] 12.345 CM7 Function:88 text` — see
`Firmware/tasks/gcs/gcs.h`.

Wire the board's UART_1 TX/RX to a USB-serial adapter on the PC. On real hardware
the receiver drives UART_3 (`RX_UART`, 416666 baud 8N1) as usual — the bridge's
`--rc-port` stands in for it only under Renode.

## 3. Bring up the link FIRST (no FDM needed)

`--dry-run` skips JSBSim and emits a fixed **20° roll** attitude. This validates
the serial connection, the FC's sensor decode/frames, and the telemetry echo without
any flight model:

```
python Scripts/board.py sim --port COM7 --dry-run
```

Expected: the `[FC] euler(deg)=` line should converge to roll ≈ **+20°**,
`armed=True` shortly after start, and `imu#` increasing (proves the IMU task is
paced by the incoming stream). If euler roll is negative or on the wrong axis,
flip the sign in `synthesize_sensors()` (clearly marked).

## 4. Run the full sim

```
python Scripts/board.py sim --port COM7
```

The bridge loads `Scripts/sim/jsbsim/aircraft/tiltrotor/tiltrotor.xml`, raises the
arm switch after `--arm-delay`, waits for the FC to report armed, then goes to
hover throttle, applies the FC's servo/motor commands to the model, and streams
synthesized sensors back.

**Every wire defaults to its SIL socket**, so a SIL run is just `board.py sim` with no flags.
The defaults apply only while `--port` is a socket, i.e. while this is a SIL run — naming a real
device turns them all off, because on a board the companion wires are physical ports nobody can
guess. Pass `none` to any one of them (`--gps-port none`) to leave that wire off, which is how
the "no receiver" and "no fix" paths stay testable. Useful flags:

| flag | default | meaning |
|---|---|---|
| `--port` | `socket://localhost:4000` | the FC's sim link. The default is a SIL run; give a real device (`COM7`, `/dev/ttyUSB0`) to drive a board |
| `--baud` | 460800 | must match the board's `GCS_BAUD_RATE` |
| `--rate` | 400 | sensor stream rate (Hz) |
| `--model` | tiltrotor | JSBSim aircraft name under `--root/aircraft/` |
| `--hover-throttle` | 0.5 | throttle held once armed, when no `--plan` is given |
| `--rc-port` | `socket://localhost:4001` | port carrying CRSF to the FC's RX UART. **The only RC path** — with `none` the FC never arms |
| `--rc-baud` | 416666 | CRSF spec default; ignored for a `socket://` URL |
| `--rc-rate` | 50 | CRSF frame rate (Hz); a real link runs 50–150 |
| `--imu-port` | `socket://localhost:4010` | socket carrying accel/gyro to the emulated BMI323. **The only IMU path** — with `none` there is no attitude |
| `--mag-port` | `socket://localhost:4011` | socket carrying the field in gauss to the emulated MMC5983. **The only mag path** |
| `--mag-rate` | 100 | magnetometer push rate (Hz). The emulated part raises drdy on every push, so this **is** the FC's mag interrupt rate — it matches the 100 Hz `mmc5983.c` programs, and pushing faster models a part the board does not have |
| `--baro-port` | `socket://localhost:4012` | socket carrying Pa/°C to the emulated BMP390. **The only baro path** |
| `--baro-rate` | 50 | barometer push rate (Hz), matching the ODR `bmp390.c` programs; also the FC's baro interrupt rate. 0 disables baro |
| `--gps-port` | `socket://localhost:4002` | port carrying UBX NAV-PVT to the FC's GPS UART. **The only GPS path** |
| `--telem-port` | `socket://localhost:4003` on V4 | the FC's second gcs link (USART6). The run checks it carries the same log lines as `--port` and answers a `crash_report` sent over it |
| `--gps-baud` | 38400 | matches `UBLOX_BAUD_RATE`; ignored for a `socket://` URL. A 100-byte NAV-PVT at 10 Hz is more than 9600 baud carries |
| `--gps-rate` | 10 | fix rate (Hz), one NAV-PVT per fix: the rate `drivers/gps/gps.c` configures the BN-880 to. Keep the two equal - KnownIssues §1.24 is what a mismatch hid |
| `--plan` | (none) | YAML flight plan to fly once armed |
| `--rc-stop` | (none) | stop sending CRSF after N seconds, imitating a receiver failsafe |
| `--hold-until-armed` | on | freeze the FDM at its IC until the FC arms |

### Flight plans

`--plan Scripts/sim/plans/hover.yaml` replays a scripted stick sequence instead
of the fixed arm-and-hover gesture. A plan is a list of timed segments that `set`
or `ramp` named channels in microseconds:

```yaml
name: yaw_step
plan:
  - {t: 0.0,  dur: 3.0}
  - {t: 3.0,  dur: 8.0, set:  {throttle: 2000}}
  - {t: 11.0, dur: 3.0, set:  {throttle: 1500}}
  - {t: 14.0, dur: 2.0, set:  {yaw: 1700}}
  - {t: 16.0, dur: 3.0, set:  {yaw: 1500}}
```

The throttle stick commands a climb rate, not power: 1500 us is the centre of
the deadband and holds the altitude captured at arming, which is the ground.
Every plan therefore climbs at full stick (1.0 m/s) before it does anything
else, or it flies its manoeuvres on the gear.

Two properties make runs comparable. **Arming is a barrier, not a timestamp** —
the plan clock starts when the FC reports armed, because the attitude-settle gate
takes a variable amount of time (measured anywhere from 3 s to ~24 s). And **`t`
is simulation time**: the FDM advances exactly one `dt` per tick, so `tick * dt`
is exact, where wall-clock pacing would move the sticks around under host load.

When the plan ends the bridge prints a check summary and exits **0 (pass) or
1 (fail)**. The checks are physics invariants — no NaN, motors inside [0,1] and
not pinned at 1.000 once airborne, servos inside ±π/2, FC actually armed — which hold of any
correct flight whatever the plan. Per-plan criteria live in the plan itself; see
**Phase-gated plans** below.

> The attitude a run settles at used to be unrepeatable and a weak regression
> signal. That was a property of the **rate** loop it was
> measured on: centred sticks commanded zero rate, so the vehicle kept whatever
> bank the transient left. `guidance.c` holds an **angle** now — centred means
> level — so there is a commanded reference to track, which is what phase gates
> compare against.

The **sensor loopback** lines are the exception: they *are* exact assertions, and
they can be, because they compare the firmware against what the bridge itself
sent rather than against an unvalidated flight model. A healthy run reads:

```
[checks] baro         2342 sent, 2331 echoed, 0 mismatched
[checks] gps          976 sent, 976 echoed, 0 mismatched
```

Both lines are silent when the sensor was not streamed, so an older plan or a
`--baro-rate 0` run still passes. `0 echoed` against a non-zero `sent` is a
failure, not a skip — that is the "FC decoded none" case.

### Phase-gated plans

A plain `plan:` is stick input: it flies, but the only thing asserted afterwards
is that the vehicle did not depart or go NaN. A **`phases:`** plan carries its
own PASS/FAIL criteria, and is what `acceptance.yaml` — the regression run — is
built from:

```yaml
name: acceptance
phases:
  - name: climb_in_roll_right
    set:    {roll: 1700, throttle: 1800}   # +12 deg of bank, +0.6 m/s climb
    settle: 4.0                            # transient — NOT gated
    hold:   12.0                           # gates checked on EVERY tick here
    gates:
      roll_deg:     {target: cmd, tol: 2.0}
      climb_mps:    {target: cmd, tol: 0.20}
      pitch_deg:    {target: 0.0, tol: 3.0}   # uncommanded → coupling gate
      yaw_rate_dps: {target: 0.0, tol: 8.0}
```

`set`/`ramp` are applied over `settle`, then the sticks are held still for
`hold`. Splitting them is the point: *did it get there* and *did it stay there*
are different questions, and only the second is a stability check.

**Gate targets.** `target: cmd` compares against what the sticks were asking
for, derived from the plan by `plan.commanded()` — roll and pitch are **angle**
commands (`(µs-1500)/500 × CFG_ANGLE_MAX_DEG`), yaw is a **rate**, throttle is a
**climb rate**. `target: <number>` compares against a constant, which is how an
axis nobody commanded gets asserted — and that is the cross-coupling check: a
roll input that drags pitch with it fails `pitch_deg` even while tracking roll
perfectly.

| gate | measured | kind |
|---|---|---|
| `roll_deg`, `pitch_deg` | FDM truth euler | per-sample |
| `yaw_rate_dps` | FDM truth body rate | per-sample |
| `climb_mps` | FDM `h-dot`, 1 s moving average | per-sample |
| `alt_drift_m` | altitude change across the hold | per-phase |
| `heading_drift_dps` | heading change ÷ hold length | per-phase |

The drift gates are the reason a long phase is worth flying: `acceptance.yaml`'s
`long_trim_hold` is 150 s of centred sticks, and nothing a 20 s plan does can
express what it asserts.

**The reference comes from the plan, not from the FC.** Comparing the firmware's
own setpoint echo against its own estimate would pass a vehicle that is
confidently wrong — the same argument as gating on FDM truth
rather than on `Attitude.euler`.

**Failures are loud and early.** The first violation prints the instant it
happens with its phase, plan time, expected and measured values, and the run
**stops** — so the failure is the last thing on the terminal instead of buried
under the remaining minutes of log. `--keep-going` surveys the rest instead.
Everything gate-related is prefixed `[gate]`, so `grep '^\[gate\]'` is the whole
report; logs, telemetry and the shell all share USART1, which is what makes that
matter. A machine-readable copy lands in `Build/sil_report.json`
(`--gate-report`), for diffing one build against another.

```
[gate] ------------------------------------------------------------
[gate] phase                 gate               worst   limit      n
[gate] climb_in_roll_right   roll_deg           0.812   2.000    4800  PASS
[gate] climb_in_roll_right   pitch_deg          3.441   3.000    4800  FAIL
[gate] not reached: level_1, climb_in_roll_left, ...
[gate] FIRST FAILURE  climb_in_roll_right/pitch_deg at plan t=63.20s
[gate]   expected +0.000, measured -3.441, error 3.441 > tol 3.000
[gate] FAIL (1 failed, 22 never ran)
```

**A gate that never ran fails.** A phase shorter than a tick, or one the run
aborted before reaching, reports `NOT RUN` and counts against the verdict — a
green line for a criterion nobody evaluated is exactly how a regression suite
stops meaning anything. Gate and channel names are validated at load, so a typo
is an error rather than a gate that silently never fires.

**Tolerances must be measured, not guessed.** `acceptance.yaml`'s are starting
values and are marked as such. Fly it several times on a known-good build, take
the worst error each gate actually reaches, set the limit near 3× that, and
record the spread in a comment — the treatment `ATTITUDE_SETTLE_PKPK_DEG` in
`bridge.py` already documents. A flaky gate is worse than no gate.

**Battery and +5V_EXT (V4).** On a board with a battery monitor (`--board flapjack-v4`) the
bridge pushes the power board's state into the emulated INA226, which also drives `EXT_FAULT`.
Plans can set `battery_v` and `ext5v_fault` beside the sticks. Because the FC will not arm
without a battery, a `pre_arm:` list sets them on sim time before arming (`plan.py` has the
format). Every such run is also checked against the FC's own log:
- each pushed change must be logged ("Battery connected", "Battery gone", "+5V_EXT
  overloaded" / "recovered") within its deadline, and nothing unpushed may be logged;
- arming before the FC could have seen a battery fails the run;
- a disarm during the plan fails the run.

`usb_then_battery`, `battery_lost_armed` and `ext5v_fault` exercise these; fly them with
`remote.sh run -b flapjack-v4 ...`. Elsewhere the power channels are ignored.

**Status LEDs (V4).** With `--led-log` (which `run-one.sh` passes on the server), Renode records
every LED change and the bridge checks the patterns the LED task (`tasks/leds/leds.c`) should drive:
- green blinks before arming and is solid once armed;
- blue is solid once Nav uses a GPS position;
- red is off while armed and healthy, and blinks at 2 Hz through any +5V_EXT fault of 0.6 s or
  more.

A shorter fault is excused, because the LED task samples the power topic only once per 125 ms
step. The checks need lock-step, since they compare Renode's virtual time with sim time.

## Wire protocol

`[0xAA][0x55][msg_id][len][payload][crc8]` — `crc8` poly 0x07, init 0x00, over
`(msg_id,len,payload)`; payload is protobuf (`sim.proto`, and `flapjack.proto` for the
log records, id 7, and the telemetry, ids 16-27). Defined identically in `Firmware/tasks/gcs/gcs.c` and the shared host
framing `Scripts/link/framing.py` (used by the bridge).

## Status / caveats

- **The CRSF path is unit-tested on the host.** `Tests/UnitTest/test_crsf.c` checks
  the firmware's deframer, CRC, channel unpack and tick→µs mapping against the spec,
  and asserts a golden frame produced by `Scripts/sim/crsf.py` byte for byte, so the
  encoder here and the decoder there cannot drift apart.
- **The UBX path is too.** `Tests/UnitTest/test_gps.c` does the same job for GPS
  against golden frames from `Scripts/sim/ubx.py`: the byte assembler (resync,
  partial frames, one-byte-at-a-time delivery), the NAV-PVT decode and its unit
  conversions, checksum rejection, and that a frame without `gnssFixOK` is **not**
  reported as a fix.
- **The sensor models come from JSBSim.** `SensorBaro.xml` and `SensorGps.xml` are
  vendored into `jsbsim/systems/` from the JSBSim distribution and included by
  `tiltrotor.xml`. Their `<noise>`/`<bias>`/`<drift_rate>` terms are **on**.
  Tune realism **there**, not in `bridge.py`. `SensorGyro.xml` (ours, not vendored) adds bias and
  noise to the body rates before `synthesize_sensors()` rotates them into the die frame; the accel
  is still exact. `SensorImu.xml` is deliberately **not** used —
  its accelerometer reports the opposite Z sign to this project's convention, and
  its magnetometer disagrees with WMM in both sign and magnitude (32.2 µT against
  ~48 µT real).
- **The FDM is sized to the real airframe** (0.85 kg, 7 in props, 1000 KV assumed
  on 6S): hover at 50 % throttle, 2:1 thrust-to-weight, tilt verified against
  measured force directions. Thrust comes from `<external_reactions>` rather than
  JSBSim's propeller model, which diverged.
  Inertias are still estimates, and `ROTOR_TMAX` (1.874 lbf per rotor) is the one
  number to replace with thrust-stand data.
- **Forward flight is approximated** by a thrust-vs-airspeed table rather than
  blade-element physics. Fine for hover and low-speed control work; revisit before
  trusting cruise or transition results.
- **The gains are provisional.** The stack flies closed-loop, but the tune is
  fitted to an estimated rotor height and unmeasured servo dynamics.
  `hover`, `yaw_step`, `roll_pitch` and `alt_hold` all pass.

---

## SIL mode (no board required)

Renode emulates the CM7 and exposes **both** UARTs as TCP servers, so the bridge
talks to sockets instead of COM ports — USART1 (sim link) on 4000 and USART3
(the RX UART, carrying CRSF) on 4001. Nothing else changes: same framing, same
protobuf messages, same `bridge.py`.

```bash
python Scripts/board.py build -b flapjack-v1 -f r -D sim --single-core
python Scripts/board.py renode -b flapjack-v1                          # terminal 1
python Scripts/board.py sim                                            # terminal 2
```

USART2 (the GPS UART) is exposed on **4002** alongside the other two. Like
USART3 it needed no Renode work beyond a frequency pin — it is a real
`UART.STM32F7_USART` in the shipped platform. `--gps-port` is optional: leave it
off and `Gps_Task` simply never sees a fix, and the GPS checks stay silent.

`renode` takes the place of `flash`; it blocks until Ctrl-C. **Restart it between
runs** rather than re-attaching the bridge. A new bridge starts JSBSim from its
initial condition, but the FC keeps everything from the last flight: its attitude
estimate, the baro datum it took at boot and the GPS origin it took at its first
fix. It would start the run believing it is wherever the last one ended. In a
`--no-lockstep` run there is a second reason: Renode keeps running while no bridge
is attached, so the gap in the sensor stream hands `Nav_Update` one enormous `dt`.
A lock-stepped Renode stays paused instead.

Timing is **lock-stepped** to Renode's virtual clock:

- Renode starts paused with an External Control server on 3345, and the bridge
  advances it one tick (2.5 ms at 400 Hz) at a time: push that tick's sensor
  samples, wait for each emulated part to acknowledge its sample, run Renode for
  exactly one dt, read what the FC sent, then step JSBSim by the same dt. The FC's
  actuator commands therefore reach the FDM one tick late, a fixed delay.
- A slow host makes a run take longer, never different: the same binary flying
  the same plan reproduces its log exactly, measured with the 16-vCPU SIL server
  fully loaded. The control rate the bridge reports is the firmware's own, in
  virtual time, so a rate below 85 % of nominal is a firmware failure.
- `Health.imu_count` against samples pushed is still the health metric — it
  should track 1:1.
- `sim --realtime` caps a lock-step run at 1x, for watching the GUI or flying its
  sticks. `--no-lockstep` on both `renode` and `sim` free-runs against wall clock
  instead, as every run used to; that needs a host that keeps Renode at 1x, and a
  run it starves is reported as `rig underdelivered` rather than as a verdict.

The FC arms itself: `bridge.py` holds throttle low with the switch up after
`--arm-delay` (2.0 s) and waits for `Status.armed`. A plan run that has not
armed after 60 s of sim time fails (`ARM_TIMEOUT_S`). The interlock that decides
when is in the firmware, not the bridge — the estimate must be converged and
still for 3 s — so arming lands anywhere from ~3 s to
~24 s in. Ground start and landing are fine; the gear no longer diverges.
