# Firmware Architecture — GNC Layers

This file is loaded automatically by Claude Code for any work under `Firmware/`. It documents the pub/sub GNC architecture so that agents implementing FreeRTOS tasks know exactly how the layers are structured.

---

## GNC Architecture

```
Sensors ──► Navigation ──► Guidance ──► Control
               ▲               ▲
             Mission ──────────┘
```

Each layer has one job, publishes one message type, and only subscribes to layers below it. No layer reads from a layer above it.

---

## Layer Reference

Every cross-layer dependency is a **subscription**. A layer's primary input is a blocking
`receive()`; every additional input is a non-blocking `receive(..., 0)` whose result is cached
locally. There is no way to read a message without subscribing to it.

Paths are relative to `Firmware/`. Each task lives in its own folder under `tasks/`;
the device and driver layers it uses sit in `devices/` and `drivers/`.

| Layer | Task source | Init fn | Update fn | Blocks on | Also subscribes (non-blocking, cached) | Publishes |
|---|---|---|---|---|---|---|
| **Sensor: IMU** | `tasks/imu/imu_task.c` (device `devices/imu.c`) | `Imu_Init()` | `Imu_Update()` | BMI323 INT1 drdy (PC5), 3 ms timeout | - | `umsg_rate_gyro_t` (first, PT1-filtered), `umsg_sensors_imu_t` |
| **Sensor: Mag** | `tasks/mag/mag_task.c` (device `devices/mag.c`) | `Mag_Init()` | `Mag_Update()` | MMC5983 INT drdy (PF3), 10 ms timeout | - | `umsg_sensors_mag_t` |
| **Sensor: Baro** | `tasks/baro/baro_task.c` (device `devices/baro.c`) | `Baro_Init()` | `Baro_Update()` | BMP390 INT drdy (PF10), 10 ms timeout | - | `umsg_sensors_baro_t` |
| **Sensor: GPS** | `tasks/gps/gps_task.c` (device `devices/gps.c`) | `Gps_Init()` | `Gps_Update()` | GPS UART RX ISR, one signal per NMEA sentence, 10 ms timeout | - | `umsg_sensors_gps_t` |
| **Sensor: RC** | `tasks/rc/rc.c` (driver `drivers/rx/rx.c` + `crsf.c`) | `Rc_Init()` | `Rc_Update()` | nothing - 50 Hz `vTaskDelay` | - | `umsg_rc_manual_t` |
| **Navigation** | `tasks/nav/nav.c` | `Nav_Init()` | `Nav_Update()` | `umsg_sensors_imu_t` | `umsg_sensors_mag_t`, `umsg_sensors_baro_t`, `umsg_sensors_gps_t` | `umsg_nav_state_t` |
| **Mission** | `tasks/mission/mission.c` | `Mission_Init()` | `Mission_Update()` | `umsg_rc_manual_t` (20 ms timeout) | `umsg_arming_request_t`, `umsg_nav_state_t` | `umsg_mission_state_t` |
| **Guidance** | `tasks/guidance/guidance.c` (altitude loop `altitude_control.c`, angle loop `attitude_control.c`) | `Guidance_Init()` | `Guidance_Update()` | `umsg_nav_state_t` | `umsg_mission_state_t`, `umsg_rc_manual_t`, `umsg_tune_pid_t` (throttle axis) | `umsg_attitude_setpoint_t`, `umsg_rate_setpoint_t` |
| **Control** | `tasks/control/control.c` (mixer `tasks/control/mixer.c`) | `Control_Init()` | `Control_Update()` | `umsg_rate_gyro_t` (4 ms timeout: PIDs and mixer step only on a fresh sample; a timeout resends the last outputs) | `umsg_rate_setpoint_t`, `umsg_mission_state_t`, `umsg_tune_pid_t` (roll/pitch/yaw axes) | motors/servos (direct), `umsg_control_status_t` (every loop) |
| **Heartbeat** (diagnostic) | `tasks/heartbeat/heartbeat.c` | - | - (inline loop) | nothing - 5 s `xTaskDelayUntil`, lowest priority | `umsg_nav_state_t`, `umsg_mission_state_t`, `umsg_sensors_gps_t`, `umsg_rc_manual_t`, `umsg_control_status_t`; reads every topic's `umsg_<topic>_count()` | a `LOG_INFO` line only |

Tasks are created and registered in `Firmware/main.c`.

**Baro and GPS are consumed by `Nav_Update`.** Baro drives a vertical complementary filter and
GPS drives the horizontal position/velocity estimate — see "The altitude and position estimate"
below.

### The RC path

A CRSF receiver drives the RX UART (`RX_UART`, 416666 baud 8N1). The byte-wise ISR in
`drivers/rx/crsf.c` reassembles frames; `Rc_Task` polls `Rx_Update()` at 50 Hz to validate and
decode them, then publishes `umsg_rc_manual_t`. Same shape as `Imu_Task` / `Mag_Task`: one task, its
device underneath, one topic out. `g_Rx` is internal to the driver — reach it through
`Rx_GetChannels()` / `Rx_IsLinkUp()`, not directly.

**`Rc_Update` publishes on its own clock, not on frame arrival.** Most polls find no completed
frame, and that is the ordinary case rather than an error. Publishing regardless is what lets a lost
link be *reported* (`link_ok` drops to 0) instead of the chain simply going quiet — a dead link
produces no frames at all, so absence of data cannot itself carry the signal. Link liveness comes
from frame *timing* in the driver (`Rx_IsLinkUp()`, `RX_LINK_TIMEOUT_US`).

This used to be two tasks with a `umsg_rx_channels_t` topic between them. That split was a
core-allocation artifact — the decode half ran on CM4 and reached CM7 through shared memory — and
once both moved to CM7 it only added a second 20 ms polling hop, doubling stick-to-guidance latency
for no benefit. The topic had exactly one subscriber.

**Everything runs on CM7; CM4 has no application tasks.** Worth knowing before putting one there:
umsg is plain FreeRTOS queues with per-core `static` topic metadata, so a message published on CM4
is invisible to a CM7 subscriber. Crossing cores needs `core/sync.c`, not umsg.

This matters for the SIL: RC is fed in as **real CRSF frames on the RX UART**, not injected
anywhere downstream, so the emulated run exercises the whole chain. The channel scaling follows the
CRSF spec exactly — `TICKS_TO_US(x) = (x - 992) * 5 / 8 + 1500`, so ticks 192/992/1792 are
1000/1500/2000 µs. Getting that mapping wrong puts a standing rate demand on all three axes with
the sticks centred, which is what `CRSF_CHANNEL_MIN/MAX` being wrong used to do.

The SIL-only `SimTelemetry_Task` (`tasks/sim/sim_telemetry.c`) subscribes to `umsg_nav_state_t`
and `umsg_mission_state_t` the same way; it blocks on nothing and runs off `vTaskDelay()` at 50 Hz.
It also subscribes to `umsg_sensors_baro_t` and `umsg_sensors_gps_t` and echoes them back to the
bridge, which asserts that what it sent is what the firmware decoded — see "The sensor loopback".

### The GPS path

A receiver drives the GPS UART (`GPS_UART`, 9600 baud 8N1) with NMEA; the byte-wise ISR in
`drivers/gps/gps.c` assembles sentences and raises a `DataReadySignal_t` as each one terminates.
`Gps_Task` wakes on that, parses with `minmea`, and publishes `umsg_sensors_gps_t` on any sentence
that carried a position. Same wait as the IMU, mag and baro tasks — the source is a UART interrupt
rather than a data-ready pin, so there is no `Exti_Register()` on this path.

**Only a sentence carrying an actual fix publishes.** A void RMC (status `V`), a GGA with
`fix_quality` 0, and the non-positional types (GSV/GST) all return non-`SUCCESS`, so a receiver
with no lock cannot be mistaken for one sitting at 0,0. This matters more than it looks: the
parser used to run and then discard every field while returning `SUCCESS`, so a fix and no fix
were indistinguishable forever.

**The driver holds exactly one assembled sentence.** The ISR assembles into its own buffer and
publishes finished sentences under a sequence lock, as `drivers/rx/crsf.c` does, so a parse never
sees a torn sentence. A second landing before `Gps_Task` consumes the first still replaces it.
Waking on the signal shrinks that window to the task's scheduling latency, but it does not close
it, so the SIL bridge still spaces the two halves of a fix half a period apart. Renode does not
pace bytes at the baud rate, so a back-to-back pair would otherwise land together.

**The driver configures the BN-880 (u-blox M8) to 5 Hz, RMC and GGA only.** The setting lives in the
receiver's RAM. The driver resends it, at most every 5 s, whenever a sentence type it disabled
(GLL, GSA, GSV, VTG) arrives, which covers a slow receiver boot and a brownout. The SIL sends only
RMC and GGA, so it never triggers this.

As with RC, the SIL feeds **real NMEA on the real UART** rather than injecting a decoded fix, so
the emulated run exercises the assembler, the checksum and minmea. `Tests/UnitTest/test_gps.c`
asserts the firmware's parse against golden sentences from `Scripts/sim/nmea.py`, the same encoder
the bridge uses, so host and firmware cannot drift apart.

### The altitude and position estimate

`Nav_Update` blocks on the IMU and does a non-blocking cached `receive` for mag, baro and GPS —
the same pattern for all three secondary inputs. What it does with them differs:

**Vertical (baro + accel).** A third-order complementary filter in `common/filter.c`
(`AltitudeFilter_t`) fusing baro-derived altitude with the vertical acceleration recovered from
the IMU. `Predict` runs at the 800 Hz IMU rate; `Correct` runs only on iterations where a NEW baro
sample arrived, which is why the two are separate calls — re-applying one measurement at 800 Hz
instead of 50 would multiply the effective gain sixteenfold. The third state is the accelerometer's
vertical bias, without which a constant offset becomes a permanent phantom climb rate.

`Nav_VerticalAccelUp()` owns the frame rotation. It applies only the "down" row of the body→NED
matrix to the specific-force vector and subtracts g. Note the project's accel convention is
`g - a` (level and still reads `(0, 0, +9.81)` in FRD), the negative of physical proper
acceleration, so no extra sign flip is needed — see the comment on that function before touching it.

**The pressure datum is taken at BOOT**, averaged over the first 50 baro samples (~1 s), so
`nav.alt` is height above wherever the board was switched on. Arming would be the better physical
reference, but nav would have to subscribe to `umsg_mission_state_t` and mission already subscribes
to `umsg_nav_state_t` — that closes a dependency cycle the layer rules forbid.

Referencing the sea-level ISA formula to a datum that is not at sea level leaves a systematic scale
error of about **+0.23 % of height per 1000 m of datum elevation** (zero at sea level). Accepted,
because every consumer is relative; `Tests/UnitTest/test_altitude.c` pins the size.

**Baro offset (GPS altitude).** Baro drifts over minutes with weather and temperature, and a
baro-only estimate follows it. `BaroOffset_t` (`common/filter.c`) estimates that offset as a
100 s low-pass of the filter's altitude against GPS altitude, and nav subtracts it from every baro
sample before `Correct`. GPS altitude is MSL, so its value at the boot datum is averaged over the
first 10 s of altitude fixes before any offset is estimated. A single fix would carry the full
~3 m of GGA noise into the reference. Only GGA carries altitude, and an RMC republishes the last
GGA's value, so nav uses only fixes with `alt_fresh` set. Tuning is `CFG_BARO_OFFSET_*` in
`cfg.h`: `tau` trades GPS noise (~0.07 m in the SIL) against lag on drift (rate x tau).

**Horizontal (GPS).** Flat-earth projection of lat/lon onto NED about an origin captured at the
first usable fix, with velocity resolved from the reported speed and course. No accel aiding, so
these step at the receiver's ~10 Hz and hold in between, while the vertical channel next door runs
at 800 Hz. A position-hold loop will want the smooth version; that is a separate job.

**Validity bits do not partition the vectors the way their names suggest**, because the sensors do
not either — baro owns the vertical and GPS owns the horizontal:

| Bit | Covers |
|---|---|
| `NAV_VALID_BARO_ALT` | `alt`, `pos_ned[2]`, `vel_ned[2]` |
| `NAV_VALID_POSITION` | `pos_ned[0..1]` |
| `NAV_VALID_VELOCITY` | `vel_ned[0..1]` |

`Gps_Task` republishes with `fix_type` 0 on a lost or timed-out fix, so nav needs no timer of its
own; the NED origin is deliberately NOT re-derived after a dropout.

### The sensor loopback

Baro and GPS are echoed back in the SIL `Telemetry` frame (`baro_pa`, `gps_lat`, `gps_lon`,
`gps_sats`, plus `*_count` pacing counters). The bridge asserts that every echo matches something
it actually sent — bit-exact for baro (both hops are binary32), within ~1.1 cm for GPS (NMEA
quantises to 5 decimal places of a minute). A run fails if the FC reports a value that was never
sent, or decodes nothing at all.

The echo is read from the **umsg topics**, not from the sim link's own decode slots. That is the
point: it covers the driver, the device and the publish, so a parser that decodes a frame and then
throws the fields away still fails the check.

The `Telemetry` frame also carries `nav_pos_ned`, `nav_vel_ned` and `nav_valid`, which are the
**opposite** of a loopback — nothing sent them to the FC. The bridge compares them against the
FDM's own truth and fails the run if altitude, climb rate or horizontal position drifts past
`NAV_*_EPS` in `bridge.py`, or if a sensor was streamed and its validity bit never appeared.
Measured against the hover plan the estimate tracks truth to 0.01 m and 0.05 m/s.

Horizontal position also needs `nav_origin_lat` / `nav_origin_lon` (`umsg_nav_origin_t`, which nav
republishes with every fix). Nav takes its origin from whichever fix it consumes first, so the
bridge cannot work it out from what it sent, and without it truth cannot be put in the FC's frame.

`Telemetry_size` is 132 bytes with the origin. `SERIAL_LINK_MAX_PAYLOAD` is 160, and `sim_link.c`
static-asserts that Telemetry fits.

### Reading the heartbeat

The firmware logs only on events, so once it has booted the debug UART goes quiet, and a healthy
idle FC looks the same as a hung one. `Heartbeat_Task` logs one line every 5 s to tell them apart:

```
HB up=10s heap=10824 armed=0 mode=0 nav_valid=0x9 | hz imu=800 mag=100 baro=50 gps=0 rc=50
nav=800 guid=800 mis=50 ctl=800 | gps fix=0 sats=0 | rc link=0 | ctl init=0xf motors=disarmed mot_wr=0 srv_wr=0
```

**Liveness comes from publish rates, not from tasks reporting on themselves.** Every task that
matters publishes once per loop, so the `hz` block is each task's loop rate. A task that stalled, or
suspended itself after a failed init, reads 0 Hz. The rates come from umsg's per-topic publish
counter (`umsg_<topic>_count()`), divided by the time that actually elapsed. The beat arriving on
time proves only that the scheduler is not saturated, because the heartbeat runs at the lowest priority.

| Field | Meaning |
|---|---|
| `up`, `heap` | Uptime in s; free heap in bytes. `heap_1` never frees, so this is also the low-water mark |
| `armed`, `mode` | From `umsg_mission_state_t`; `mode` is the `umsg_mission_mode_t` value |
| `nav_valid` | `umsg_nav_state_t.valid`, the NAV_VALID bits below (`0x9` = attitude + baro altitude) |
| `hz ...` | Publish rate per topic: imu 800, mag 100, baro 50, rc 50, nav/guid 800, mis 50, ctl 800 nominal. The SIL streams the IMU at 400 (bridge `--rate`), so imu/nav/guid/ctl read 400 there |
| `gps fix`, `sats` | Last `umsg_sensors_gps_t` |
| `rc link` | `link_ok`: 1 link up, 0 down |
| `ctl init` | `CONTROL_INIT_*` bits from `umsg_control_status_t`; see below |
| `motors` | `disarmed` / `arming` (ESC handshake in progress) / `armed` |
| `mot_wr`, `srv_wr` | Successful motor / servo writes per second; ~800 each when armed, 0 when disarmed |

`ctl init` is a bitmask that `Control_Init` builds as each step succeeds: `0x1` motors, `0x2`
servos, `0x4` mixer, `0x8` pid. `0xf` is fully initialized. `Control_Init` stops at the first
failure, so the first clear bit is the step that failed, and every bit above it is clear because
that step never ran. A failed servo init reads `0x1`.

Blind spots:
- **`gps=0` is ambiguous.** The GPS task publishes only while it has a fix, so 0 Hz means either no
  lock or no GPS at all.
- **Write counts mean "commanded", not "moving".** DShot telemetry is off and servo PWM is
  open-loop, so nothing confirms that a motor spins or a servo moves. `mot_wr` stalling while
  `motors=armed` does reliably mean the ESCs are not being driven.
- **The first beat under-reads** the IMU chain (imu/nav/guid), because the IMU spends part of the
  first 5 s in reset and self-calibration.
- **Rates are exact only with one publisher per topic.** `umsg_publish` increments the counter
  without a lock, so a topic published from two tasks, or from a task and an ISR, loses counts.
  Every topic has a single publishing task today.

---

## FreeRTOS Task Pattern

Every layer's `_Update` function blocks internally on `portMAX_DELAY` on its primary input subscription. The task body is therefore trivial — no `vTaskDelay` needed.

```c
void nav_task(void* args) {
    Nav_Init();
    while (1) {
        Nav_Update();   // blocks until IMU publishes
    }
}
```

```c
void sensor_imu_task(void* args) {
    while (1) {
        SensorImu_Update();   // blocks on hardware ready (ISR notification or poll)
    }
}
```

### Secondary inputs: subscribe with a local cache

A layer that needs a message it does not block on subscribes with **length 1** — the FreeRTOS port
uses `xQueueOverwrite` for length-1 queues, so the queue always holds the latest value — and then
does a `receive(..., 0)` each iteration. `receive()` **consumes**, so the value must be cached in
the layer's static state; otherwise the layer sees the message only on the iteration it arrived and
garbage (or a stale default) on every other one. This matters because secondary inputs are usually
slower than the loop: RC publishes at 50 Hz while Guidance runs at nav rate (800 Hz).

```c
// in Xxx_Init()
s_Xxx.rc_sub = umsg_rc_manual_subscribe(1, 1);

// in Xxx_Update(), each iteration
umsg_rc_manual_receive(s_Xxx.rc_sub, &s_Xxx.rc, 0);   // keeps last value if nothing new
```

Where the consumer must distinguish "never received" from "received earlier", pair the cache with a
`have*` flag (see `Mission_t.haveRc` / `Mission_t.haveNav`) rather than testing the return value of
a single `receive()` — arming must not depend on a message landing in that exact iteration.

There is no `peek()`. `umsg_publish()` does not retain the caller's pointer: it copies into each
subscriber queue and returns, so published buffers do not need static lifetime.

The natural task rates emerge from the blocking receive:
- **IMU task** → drives Nav at IMU ODR (800 Hz) and paces Control directly
- **Nav task** → drives Guidance at IMU rate
- **Guidance task** → updates Control's cached rate setpoint at nav rate
- **Mission task** → driven by RC link rate (~150 Hz)

### Data-ready interrupts

The IMU, mag and baro tasks all wait on their part's data-ready pin rather than polling, so each
runs at the rate the part actually produces samples: BMI323 800 Hz, MMC5983 100 Hz, BMP390 50 Hz.
GPS waits the same way but on its UART RX ISR, one signal per completed NMEA sentence (~20/s from a
10 Hz receiver). RC still polls at 50 Hz.

The wait is `ulTaskNotifyTake (pdTRUE, <timeout>)`, **never `portMAX_DELAY`**. The timeout is the
old poll period, so a board or an emulator that never toggles the pin degrades to exactly the
previous polling behaviour instead of stalling with no fault. Keep it that way — a missed edge on
an interrupt-only sensor task is silent.

Nothing below `tasks/` knows about FreeRTOS. A task passes a `DataReadySignal_t`
(`drivers/device.h`) into `<Sensor>_Init()`; the backend calls `Exti_Register()`
(`drivers/io/exti.h`) and the ISR calls back through `Notify`. A NULL signal means "poll", and the
backend then leaves the part's interrupt output alone. **The signal is not tied to EXTI** — the GPS
raises the same type from its UART RX ISR, with no pin and nothing to enable on a part.

The signal also carries `irqPriority`, because the constraint it exists for belongs to `Notify`: an
ISR calling a FreeRTOS `...FromISR` API must sit numerically at or above
`configMAX_SYSCALL_INTERRUPT_PRIORITY` (5 here), which the task layer static-asserts.

The three interrupt pins must differ in PIN NUMBER, not just port: EXTI multiplexes one port per
line. 5, 3 and 10 are distinct, and lines 5 and 10 share the `EXTI9_5` / `EXTI15_10` vectors, which
is why `drivers/io/exti.c` is a shared dispatcher rather than a handler per driver.

**SPI5 carries both the mag and the baro**, so every transfer takes that bus's mutex for the whole
chip-select assertion (`drivers/bus/spi.c`). Interrupt-driven tasks are no longer aligned to a
common tick, and without the lock a task preempted mid-transaction leaves both parts selected and
the transfers interleave. A corrupted mag read is checked by nothing, reaches Madgwick as attitude,
and lands in the altitude estimate as hundreds of metres.

---

## umsg Message Types

Generated message structs are in `Firmware/msgs/umsg/`. The JSON definitions are the source of truth at `Firmware/msgs/umsg/defs/`.

| Header | Struct | Key fields |
|---|---|---|
| `umsg_rate.h` | `umsg_rate_gyro_t` | `timestamp_us`, `xyz_dps[3]` (deg/s, through a `CFG_GYRO_LPF_HZ` PT1, 150 Hz) |
| `umsg_sensors.h` | `umsg_sensors_imu_t` | `timestamp_us`, `gyro[3]` (deg/s, unfiltered), `accel[3]` (m/s²), `temperature` |
| `umsg_sensors.h` | `umsg_sensors_mag_t` | `timestamp_us`, `field[3]` (normalised) |
| `umsg_sensors.h` | `umsg_sensors_baro_t` | `timestamp_us`, `pressure`, `temperature` |
| `umsg_sensors.h` | `umsg_sensors_gps_t` | `timestamp_us`, `lat`, `lon` (double, degrees), `alt`, `speed`, `course`, `fix_type`, `sats`, `alt_fresh` (this sentence carried `alt`: GGA only) |
| `umsg_rc.h` | `umsg_rc_manual_t` | `roll`, `pitch`, `yaw` (−1..1, pitch positive = stick back), `throttle` (0..1), `arm_switch` (AUX1, latched with hysteresis), `link_ok` (from `Rx_IsLinkUp()`, reported only) |
| `umsg_nav.h` | `umsg_nav_state_t` | `quat[4]`, `euler[3]` (deg), `gyro[3]` (deg/s), `pos_ned[3]`, `vel_ned[3]`, `alt`, `valid` |
| `umsg_mission.h` | `umsg_mission_state_t` | `mode` (`eMissionMode_t`), `target_pos[3]`, `target_heading`, `armed` |
| `umsg_attitude.h` | `umsg_attitude_setpoint_t` | `roll_rad`, `pitch_rad`, `yaw_rate_rads`, `thrust` (0..1, altitude loop already closed) |
| `umsg_rate.h` | `umsg_rate_setpoint_t` | `xyz_rads[3]` (rad/s), `thrust` (0..1, passed through to the mixer) |
| `umsg_control.h` | `umsg_control_status_t` | `init_ok` (`CONTROL_INIT_*` bits), `motor_state` (disarmed/arming/armed), `motor_writes`, `servo_writes` (running totals of successful writes) |

### Unit conventions

- **Gyro rates in `umsg_rate_gyro_t`, `umsg_sensors_imu_t` and `umsg_nav_state_t`**: degrees/second — matches the IMU driver and Madgwick filter input.
- **`timestamp_us`** on every sensor message: `GetMicroseconds()` at the sample, taken in the data-ready ISR (sentence end for GPS), or at the read on the timeout path. Consumers take `dt` from it, never from when they received the message. It wraps every ~71 min; difference it unsigned, or signed when two stamps can arrive out of order.
- **Two gyro topics, on purpose**: `rate.gyro` is what the rate loop closes on and is where rate-loop filtering belongs; `sensors.imu` stays wideband for Nav.
- **Mixer saturation reaches the rate PIDs a sample late.** `Mixer_MixMotors` / `Mixer_MixServos`
  return a `MIXER_SAT_HIGH/LOW` mask of the axes they scaled back, by the sign of each command, and
  Control sets `PidAxis_t.limitHigh/limitLow` from it before the next update, so an axis stops
  integrating into a limit the mixer, not its own +/-1 clip, imposed. The collective offset is not
  reported: it spends thrust, and the altitude loop does not hear about it.
- **`rate.setpoint.xyz_rads[]`**: radians/second — `control.c` converts to deg/s via `RAD2DEG()` before the rate PID.
- **Thrust** in `attitude.setpoint` and `rate.setpoint` is a normalised 0..1 collective with the
  altitude loop already closed (or the raw stick without `NAV_VALID_BARO_ALT`). Control does not
  look at altitude.
- **The altitude loop's climb rate** (`altitude_control.c`) must always equal the rate the altitude
  target is actually walking at, zero whenever the target is stationary. It is subtracted from the
  measured climb rate in the vertical damping term, so a value the target is not really moving at
  becomes a feedforward the loop will chase.

### NAV_VALID bits (`umsg_nav_state_t.valid`)

Generated into `msgs/umsg/umsg_nav.h` from the `valid` enum in
`msgs/umsg/defs/nav.json` — edit the JSON and regenerate, not the header:

| Bit | Macro | Meaning |
|---|---|---|
| 0 | `NAV_VALID_ATTITUDE` | Attitude (quat/euler) is valid — always set when IMU is running |
| 1 | `NAV_VALID_POSITION` | `pos_ned[0..1]` (horizontal) is valid — set while GPS has a fix |
| 2 | `NAV_VALID_VELOCITY` | `vel_ned[0..1]` (horizontal) is valid — set while GPS has a fix |
| 3 | `NAV_VALID_BARO_ALT` | `alt`, `pos_ned[2]`, `vel_ned[2]` (vertical) are valid — set once the baro datum is taken |

The flags split by sensor, not by vector: baro owns the vertical and GPS the horizontal, and either
can be valid without the other (`nav.c`, where `msg.valid` is built).

Guidance must check `NAV_VALID_ATTITUDE` before using attitude data; Control no longer reads Nav.

### Mission modes (`umsg_mission_mode_t`)

Defined in `msgs/umsg/defs/mission.json`:

```c
EMISSION_MODE_ALTITUDE_HOLD = 0   // the flight mode (implemented)
EMISSION_MODE_POSITION_HOLD = 1   // stub
EMISSION_MODE_WAYPOINT      = 2   // stub
EMISSION_MODE_RTL           = 3   // stub
```

There is **one** flight mode and `mission.c` selects it unconditionally - there is
no mode switch and no manual alternative. It holds altitude on the throttle stick
(which commands a climb rate) and attitude on roll and pitch. `EMISSION_MODE_MANUAL`
was removed with the second mode; the degraded-sensor paths that used to look like
it are still there, in Guidance: throttle passthrough without
`NAV_VALID_BARO_ALT` (`altitude_control.c`), and a rate command without
`NAV_VALID_ATTITUDE` (`attitude_control.c`). Those are
sensor failures, not modes.

---

## Adding or Changing a Message Type

1. Edit the appropriate JSON in `Firmware/msgs/umsg/defs/`
2. Regenerate, normally via the board tool (it does proto + umsg together):
   ```
   python Scripts/board.py gen
   ```
   The underlying call is:
   ```
   python Vendor/umsg/umsg_gen/umsg_gen/umsg_gen.py -d Firmware/msgs/umsg/defs -o Firmware/msgs/umsg
   ```
   Generated `umsg_<topic>.h` / `<topic>.c` land in `Firmware/msgs/umsg/`. The umsg
   *core* is not generated - it is compiled straight from `Vendor/umsg/umsg_lib/core/`
   (see `UMSG_ROOT` in the root `CMakeLists.txt`).
3. Re-run CMake configure
4. Update any layer that subscribes to or publishes the changed type

---

## What Is Not Yet Implemented

- **RC failsafe behaviour** — the receiver driver *detects* a lost link (`Rx_IsLinkUp()`, 1 s per the
  CRSF spec) and reports it through `rc.manual.link_ok` and a log line, but nothing acts on it: the
  channels keep their last values and the vehicle keeps flying them. Choosing an action is open, and
  a controlled descent is blocked on the missing altitude estimate below
- **Accel-aided horizontal estimation** — `pos_ned[0..1]` / `vel_ned[0..1]` come straight from the
  GPS fix at ~10 Hz and hold between fixes. Position hold wants them propagated through the
  accelerometer between fixes, the way the vertical channel already is. The vertical filter is the
  template; the missing piece is that the horizontal channels need the full body→NED rotation
  rather than just its bottom row
- **GPS altitude only trims the baro** - it bounds the baro's slow drift through `BaroOffset_t`,
  but is not a vertical measurement in its own right, so a failed baro still has no cross-check.
  A GPS dropout freezes the offset at its last value
- **Autonomous guidance modes** — `guidance.c` implements the single altitude-hold/attitude mode only; `POSITION_HOLD`, `WAYPOINT` and `RTL` are enumerated but unwired
- **Gyro bias in the rate loop** — Madgwick's learned bias corrects attitude only, so yaw (a pure
  rate command) turns at the bias: 0.065 °/s in the SIL. Deferred until hardware logs show the real
  residual bias. Tried in the SIL first: subtracting it on roll and pitch coupled Nav's bias learner
  to the vehicle and tripled pitch scatter in a long hover; yaw only removed the drift and moved
  nothing else. Start from yaw only (KnownIssues §1.23)
- **PID gain tuning** — gains come from `CFG_PID_*` macros in the target config; the rate loop is wired but untested

---

## Core Loop Notes

- `GetMicroseconds()` is available everywhere via `core/core_shared.h` for dt calculation
- `portMAX_DELAY` requires `#include "FreeRTOS.h"` (include path provided by CMake via `FREERTOS_ROOT/include`)
- Armed state for motor output comes from `control.c`'s cached `umsg_mission_state_t` subscription, not from the old `Fc_IsArmed()` / `g_Flight.isArmed`
- The old `fj_task.c` / `scheduler.c` loop is being replaced entirely — do not add new work there
