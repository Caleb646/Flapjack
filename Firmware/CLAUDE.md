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
| **Sensor: IMU** | `tasks/imu/imu_task.c` (device `devices/imu.c`) | `Imu_Init()` | `Imu_Update()` | BMI323 INT1 FIFO watermark (PC5): 4 frames of 3.2 kHz, so 800 Hz; 3 ms timeout | - | `umsg_rate_gyro_t` (first, PT1-filtered at 3.2 kHz), `umsg_sensors_imu_t` (batch mean) |
| **Sensor: Mag** | `tasks/mag/mag_task.c` (device `devices/mag.c`) | `Mag_Init()` | `Mag_Update()` | the primary mag's INT drdy (V1 MMC5983 PF3, V4 IST8310 PF3), 10 ms timeout | - | `umsg_sensors_mag_t` (uT, calibrated - see "Mag calibration"; `raw` before the calibration) |
| **Sensor: Baro** | `tasks/baro/baro_task.c` (device `devices/baro.c`) | `Baro_Init()` | `Baro_Update()` | the primary baro's INT drdy (V1 BMP390 PF10, V4 BMP581 PF10), 10 ms timeout | - | `umsg_sensors_baro_t` |
| **Sensor: GPS** | `tasks/gps/gps_task.c` (device `devices/gps.c`) | `Gps_Init()` | `Gps_Update()` | GPS UART RX ISR, one signal per UBX frame, 10 ms timeout | - | `umsg_sensors_gps_t` |
| **Sensor: Power** | `tasks/power/power_task.c` (device `devices/power.c`) | `Power_Init()` | `Power_Update()` | nothing - 50 ms `vTaskDelayUntil` (20 Hz) | - | `umsg_power_battery_t` (every period) |
| **Sensor: RC** | `tasks/rc/rc.c` (driver `drivers/rx/rx.c` + `crsf.c`) | `Rc_Init()` | `Rc_Update()` | nothing - 50 Hz `vTaskDelay` | - | `umsg_rc_manual_t` |
| **Navigation** | `tasks/nav/nav.c` | `Nav_Init()` | `Nav_Update()` | `umsg_sensors_imu_t` | `umsg_sensors_mag_t`, `umsg_sensors_baro_t`, `umsg_sensors_gps_t` | `umsg_nav_attitude_t` (every IMU sample), `umsg_nav_position_t` (every 10 ms of sample time), `umsg_nav_origin_t` (every fix) |
| **Mission** | `tasks/mission/mission.c` | `Mission_Init()` | `Mission_Update()` | `umsg_rc_manual_t` (20 ms timeout) | `umsg_arming_request_t`, `umsg_nav_attitude_t`, `umsg_sensors_imu_t` (boot gyro check), `umsg_status_request_t`, `umsg_power_battery_t` (no arming without a battery) | `umsg_mission_state_t` |
| **Guidance** | `tasks/guidance/guidance.c` (altitude loop `altitude_control.c`, attitude loop `attitude_control.c`) | `Guidance_Init()` | `Guidance_Update()` | `umsg_nav_attitude_t` | `umsg_nav_position_t`, `umsg_mission_state_t`, `umsg_rc_manual_t`, `umsg_tune_pid_t` (throttle axis) | `umsg_attitude_setpoint_t` (on each new position), `umsg_rate_setpoint_t` (every loop) |
| **Control** | `tasks/control/control.c` (mixer `tasks/control/mixer.c`) | `Control_Init()` | `Control_Update()` | `umsg_rate_gyro_t` (4 ms timeout: PIDs and mixer step only on a fresh sample; a timeout resends the last outputs) | `umsg_rate_setpoint_t`, `umsg_mission_state_t`, `umsg_tune_pid_t` (roll/pitch/yaw axes), `umsg_power_battery_t` (the USB-only interlock) | motors/servos (direct), `umsg_control_status_t` and `umsg_actuator_outputs_t` (every loop), `umsg_control_rate_loop_t` (every armed step) |
| **LEDs** (diagnostic) | `tasks/leds/leds.c` | - | - (inline loop) | nothing - 125 ms `vTaskDelayUntil`, lowest priority | `umsg_mission_state_t`, `umsg_nav_position_t`, `umsg_sensors_gps_t`, `umsg_rc_manual_t`, `umsg_power_battery_t`; reads the IMU, mag and baro `umsg_<topic>_count()` | the status LEDs only |
| **GCS** (ground link) | `tasks/gcs/gcs.c` (task loops `gcs_task.c`, shell commands `command.c`, telemetry `telemetry.c`) | `Gcs_Init()`, `Telemetry_Init()`, `Gcs_UsbStart()` | `Gcs_RxUpdate()`, `Gcs_TxUpdate()` + `Telemetry_Update()`, `Gcs_UsbUpdate()` | `gcsrx`: a byte on any link; `gcstx`: a log line (drains the CM4's log), or the next 10 ms telemetry pass; `gcsusb` (V4): TinyUSB's event queue | `gcstx`, for telemetry: nav attitude, position and origin, `attitude.setpoint`, `actuator.outputs`, `mission.state`, `rc.manual`, `sensors.gps`, `sensors.baro`, `sensors.imu_status`, `sensors.mag`, `power.battery`, `control.status`, `control.rate_loop`, `status.request`, `gcs.stream`; reads every topic's `umsg_<topic>_count()` for the Heartbeat | `umsg_arming_request_t`, `umsg_tune_pid_t`, `umsg_status_request_t`, `umsg_gcs_stream_t` (one per shell command) |

Tasks are created and registered in `Firmware/main.c`. The gcs owns the board's ground links:
`GCS_UART` (the debug UART) everywhere, plus `GCS_TELEM_UART` (USART6, J3's WiFi bridge, with
RTS/CTS) and `GCS_USB` (the USB-C port, CDC on OTG FS through TinyUSB, `drivers/usb/`) on V4.
Every byte on the wire is a frame, log lines included, and every frame goes out on every link,
each into that link's one ring, in order; a link with no room drops its own copy. The ports'
priority rings go unused: their reader empties them first, between any two bytes, which would
put one frame inside another. Each `LOG_*` call is one
`Log` record (frame id 7, `flapjack.proto`): uptime in ms, level, core, `__func__`, `__LINE__`
and the text, cut at 180 bytes with a trailing `~`. `core/log/logger.c` formats it into a static
buffer under a mutex, so two tasks logging at once cannot mix their lines, and a call from an
interrupt is dropped. The host prints a record as one line (`link/telemetry.py`'s `format_log`);
nothing on the wire is readable in a plain terminal, so watch the port with `board.py bench log`.
`UsbPort_t` (`drivers/usb/usb.h`) mirrors `UartPort_t`: the same two rings and all-or-nothing
writes. A UART's TC interrupt empties its rings; the USB port's are emptied into
TinyUSB by the `gcsusb` task, which a write wakes by pending the OTG interrupt, so a write never
waits on it. While no host has the port open (DTR) its writes are discarded, so a closed port
never fills. Shell commands are accepted from any link, each through its
own deframer. In the SIL the sim link's frames go out the same way. `main.c` hands the sim link
`Gcs_SendFrame`, so `drivers/sim_link/` never includes a task header.

### Which parts a board has

Each fitted sensor part is described by `<PART>_*` macros in the board header
(`BMI323_SPI_BUS_ID`, `IST8310_I2C_ADDRESS`, `BMP581_INT_GPIO_PIN`, `MMC5983_ALIGN`,
`UBLOX_UART_BUS_ID`...). Each of `devices/imu.c`, `mag.c`, `baro.c` and `gps.c` turns the
parts the board names into a const list, one `#if defined(<PART>_..._BUS_ID)` block per part
it knows, and each entry pairs the backend's init (`Ist8310_Init`, ...) with a
`SerialDeviceDesc_t` (`drivers/device.h`: name, bus, chip select / I2C address / baud,
data-ready pin). Backends read their wiring from nothing else, and every backend always
compiles; `--gc-sections` drops the ones no board names. Adding a part touches its backend, one
block in its `devices/<class>.c`, and the board header.

**Order is priority, and only the primary runs.** The first entry a board declares is the
primary, and every sensor task starts that one alone (warning if the board declares more).
Running the others is future work: the plan is one umsg channel per instance, with Nav staying
on channel 0, and one notification bit per instance so a part with no data-ready line is not
starved by a faster neighbour.

**Baro and GPS are consumed by `Nav_Update`.** Baro drives a vertical complementary filter and
GPS drives the horizontal position/velocity estimate — see "The altitude and position estimate"
below.

### The USB-only interlock

On V4 the FC also runs from USB alone. Then the ESCs and servos are unpowered, and a motor or
servo pin driven high back-feeds them through the power board's series resistors (about 10 mA
each). `Power_Task` reads the INA226 every 50 ms and publishes `power.battery`: `present` once the
bus is above 5.5 V on 3 reads in a row, gone after 10 below. A failed read changes nothing, and an
INA226 that never answers leaves `present` at 0, the safe side.

- **Control** (`Control_FollowBattery`) runs the BLHeli settings pass and gives the servos their
  neutral pulse only when a battery appears while disarmed, and parks the servos at 0 us (pin
  held low) when it goes. Until then the motor lines idle low and the servos sit at 0 us. The
  settings pass used to run in `main.c` before the scheduler; it now stalls everything below
  Control for up to 5 s (`ENTRY_WINDOW_US`), always disarmed. A BLHeli_S ESC answers only while
  it powers up, about 3 s in, so the pass reaches it only when the ESC powers up with it, never
  after an FC-only reset or a reflash: those log `no bootloader response`, and the ESC keeps
  its settings.
- **Mission** refuses to arm without one ("no battery"), so `arm_ready` and the green LED follow.
- **A battery lost while armed changes nothing** until disarm: that is a sagging pack in flight,
  and cutting the outputs is worse than the back-feed.
- **Boards with no INA226** (V1, nucleo, and the V1 SIL) publish `monitored = 0`, `present = 1`, so they
  behave as before, except that the settings pass now runs in the Control task on its first
  iteration.

The same task watches `EXT_FAULT` (`PH15`, the TPS2553 `/FAULT` for +5V_EXT: GPS, receiver,
telemetry). An EXTI on both edges latches a short overload between polls; it is logged, reported
as `ext5v_fault`, and blinks the red LED.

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

The gcs's telemetry reads `rc.manual.link_ok` for `Status.rc_link_up`, and echoes baro
and GPS back to the ground, which in the SIL asserts that what it sent is what the firmware
decoded — see "Telemetry" and "The sensor loopback".

### The GPS path

A receiver drives the GPS UART (`UBLOX_UART_BUS_ID`, 38400 baud 8N1) with UBX; the byte-wise ISR in
`drivers/gps/gps.c` syncs on `B5 62`, assembles frames and raises a `DataReadySignal_t` as each one
completes. `Gps_Task` wakes on that, verifies the Fletcher checksum, decodes NAV-PVT and publishes
`umsg_sensors_gps_t`. Same wait as the IMU, mag and baro tasks — the source is a UART interrupt
rather than a data-ready pin, so there is no `Exti_Register()` on this path.

**One NAV-PVT carries the whole fix**: position, MSL altitude, the receiver's Doppler NED velocity,
and its own 1-sigma `h_acc` / `v_acc`. Nav uses the accuracies as gates
(`CFG_NAV_GPS_MAX_H_ACC_M` / `_V_ACC_M`): a fix past the horizontal bound counts as no fix, and
the baro trim needs a 3D fix inside the vertical one.

**Only a frame carrying an actual fix publishes.** A NAV-PVT without `gnssFixOK` or with a
`fixType` outside 2-4, any other message, and a bad checksum all return non-`SUCCESS`, so a
receiver with no lock cannot be mistaken for one sitting at 0,0.

**The driver holds exactly one assembled frame.** The ISR assembles into its own buffer and
publishes finished frames under a sequence lock, as `drivers/rx/crsf.c` does, so a parse never
sees a torn frame. A second landing before `Gps_Task` consumes the first still replaces it; with
one NAV-PVT per fix there is nothing else on the wire to collide with.

**The driver configures the BN-880 (u-blox M8) to 10 Hz NAV-PVT over UBX only, at 38400**:
CFG-RATE, CFG-MSG, then CFG-PRT last, because CFG-PRT moves the receiver to 38400 and UBX-only.
10 Hz is because the translation correction measurably needs it (KnownIssues §1.24), and 38400
because 10 NAV-PVTs a second do not fit in 9600. The setting lives in the receiver's RAM, and the
receiver comes back from a power-up or a brownout at 9600 talking NMEA, which reads as noise at
38400. So the trigger is **silence**: no checksum-valid UBX frame for 1 s (`GPS_SILENCE_US`), or a
`$` (a receiver at 38400 that lost its protocol setting). The driver then sends the config at
9600 and again at 38400, switching the port between them, and leaves it at 38400. It retries at
most every 5 s, so a board with no receiver attached costs one ~70 ms attempt every 5 s. The SIL
starts sending fixes after the FC's first telemetry, so it sees at most one attempt at boot and none
after.

As with RC, the SIL feeds **real UBX on the real UART** rather than injecting a decoded fix, so
the emulated run exercises the assembler, the checksum and the decode. `Tests/UnitTest/test_gps.c`
asserts the firmware's parse against golden frames from `Scripts/sim/ubx.py`, the same encoder
the bridge uses, so host and firmware cannot drift apart.

### Mag calibration

`devices/mag.c` publishes the field in uT, body frame, as `W * (raw - b)`: `b` is
`CFG_MAG_HARD_IRON_UT` and `W` is `CFG_MAG_SOFT_IRON` (`target/cfgs/cfg.h`), applied after the
die and board rotations. Body frame because the iron that distorts the field (motors, battery,
wiring) is bolted to the airframe. The real build carries identity until the vehicle has been
calibrated.

The mag task also publishes the uncalibrated body-frame field (`sensors.mag` `raw`), which the
`MagRaw` telemetry carries once a stream command turns it on. To calibrate, run
`python Scripts/board.py magcal --port COM4` on any build: it turns `MagRaw` on at 25 Hz on that
link, captures while you tumble the complete airframe through every orientation for a minute or
so, turns it back off, fits an ellipsoid and prints the two constants. It refuses a capture that
does not cover enough directions. `magcal <capture file>` fits raw bytes saved off a link that
was streaming `MagRaw`.

The SIL bridge distorts its field with a known model (`MAG_HARD_IRON_G` / `MAG_SOFT_IRON` in
`Scripts/sim/bridge.py`), and the sim build (`SIM_HIL`) carries its exact inverse, so every SIL
flight runs the calibrated path. `board.py sim --tumble 60 --stream MagRaw:25 --capture FILE`
sweeps the attitude through the sphere before arming; `magcal FILE` recovers the model's offset
exactly, and its soft-iron inverse to 1e-5 given `--field-ut 50`. Nothing downstream depends on
the magnitude (Madgwick normalises), which is why the fit's default scale, the ellipsoid's mean
radius, is good enough without knowing the local field.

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
altitude (`-nav.position.pos_ned[2]`) is height above wherever the board was switched on. Arming
would be the better physical reference, but nav would have to subscribe to `umsg_mission_state_t`
and mission already subscribes to nav's topics — that closes a dependency cycle the layer rules forbid.

Referencing the sea-level ISA formula to a datum that is not at sea level leaves a systematic scale
error of about **+0.23 % of height per 1000 m of datum elevation** (zero at sea level). Accepted,
because every consumer is relative; `Tests/UnitTest/test_altitude.c` pins the size.

**Baro offset (GPS altitude).** Baro drifts over minutes with weather and temperature, and a
baro-only estimate follows it. `BaroOffset_t` (`common/filter.c`) estimates that offset as a
100 s low-pass of the filter's altitude against GPS altitude, and nav subtracts it from every baro
sample before `Correct`. GPS altitude is MSL, so its value at the boot datum is averaged over the
first 10 s of altitude fixes before any offset is estimated. A single fix would carry the full
~3 m of receiver noise into the reference. Only a 3D fix within `CFG_NAV_GPS_MAX_V_ACC_M` counts
as an altitude fix. Tuning is `CFG_BARO_OFFSET_*` in `cfg.h`: `tau` trades GPS noise (~0.07 m in the SIL) against lag on drift (rate x tau).

**Horizontal (GPS).** Flat-earth projection of lat/lon onto NED about an origin captured at the
first usable fix. `HorizontalFilter_t` (`common/filter.c`) carries position and velocity forward
through the accelerometer, rotated by the full body→NED matrix, on every IMU sample, and each fix
corrects it with NAV-PVT's position and NED velocity at the receiver's 10 Hz. Nav publishes the
filter's state, so `pos_ned[0..1]` and `vel_ned[0..1]` move smoothly between fixes instead of
stepping. Same predict/correct split as the vertical channel, for the same reason.

**Validity bits do not partition the vectors the way their names suggest**, because the sensors do
not either — baro owns the vertical and GPS owns the horizontal:

| Bit | Covers |
|---|---|
| `NAV_VALID_BARO_ALT` | `pos_ned[2]`, `vel_ned[2]` |
| `NAV_VALID_POSITION` | `pos_ned[0..1]` |
| `NAV_VALID_VELOCITY` | `vel_ned[0..1]` |

`Gps_Task` republishes with `fix_type` 0 on a lost or timed-out fix, so nav needs no timer of its
own; the NED origin is deliberately NOT re-derived after a dropout.

### Telemetry

`tasks/gcs/telemetry.c` (every build) sends the small messages at the end of
`msgs/proto/defs/flapjack.proto` on every gcs link, frame ids 16-27. It runs in `gcstx`, whose
wait for a log line times out at the next 10 ms pass (`Telemetry_Update` returns the ticks), so
nothing goes faster than 100 Hz. One const table says when each goes out: when its topic has
news and its period has passed since it last went out, or when its keepalive is due, so a
ground station that connects late still learns the arm state and the origin. The rates are the
same on every link, because the default set fits the telemetry radio (`GCS_TELEM_UART`, budgeted
at 10 kB/s): one rate per message, and changing it is one table entry.

| Message | Carries | Sent |
|---|---|---|
| `Attitude` | nav euler, setpoint euler, accel residual, `mixer_sat` (ORed since the last one), `timestamp_us` | 50 Hz |
| `Position` | `pos_ned`, `vel_ned`, `timestamp_us` | 50 Hz, when Nav published a new one |
| `GpsFix` | lat, lon, alt, sats | each `sensors.gps` publish |
| `Baro` | pressure | each `sensors.baro` publish |
| `Origin` | NED origin lat, lon | on change, and every 1 s |
| `Status` | armed, RC link up, `nav_valid` | on change, and every 1 s |
| `Power` | bus V and A, present, `ext5v_fault` | on a change of present or the fault, and every 0.5 s |
| `Health` | IMU, baro and GPS sample counts | every 1 s |
| `Heartbeat` | uptime, free heap, idle share, the topic rates, mode, control init, motor state and write rates | every 5 s, and at once on the `status` command; see "Reading the heartbeat" |
| `Actuators` | `actuator.outputs`: motors, servo us, that loop's saturation, `timestamp_us` | 50 Hz while armed |
| `RateLoop` | `control.rate_loop` for one axis: setpoint, gyro, P, I, D and output (armed only) | off |
| `MagRaw` | `sensors.mag` `raw`: the uncalibrated body-frame field | off |

**A stream command sets one message's rate**, on every link, until the next reset
(`StreamCmd`: frame id, Hz, 0 for off, or `reset` for the default; and for `RateLoop`, the axis
it carries, since tuning goes an axis at a time). That is how the tuning set goes on
(`RateLoop` and `Actuators` at 100 Hz: the GUI's "Tuning streams", or `board.py sim --stream
RateLoop:100:pitch`) and how `magcal` gets `MagRaw`, with no rebuild. Measured over the SIL
hover: 5.9 kB/s by default, 10.7 kB/s with the tuning set. `command.c` logs each one
(`Shell: stream 26 at 100 Hz, axis 1`), because `gcstx` must not log.

`GCS_MAX_PAYLOAD` (160) is larger than every one of them; `telemetry.c` static-asserts it. Only
the `Log` record is bigger, and it takes its own path (`Gcs_SendLog`).

### The sensor loopback

`Baro` and `GpsFix` echo back what the firmware decoded, one frame per publish. The bridge
asserts that every echo matches something it actually sent: baro within `BARO_PA_EPS` (the value
goes through the emulated part's ADC count and the driver's compensation), and GPS to the 1e-7
degree NAV-PVT carries, which the bridge rounds to before it compares. A run fails if the FC
reports a value that was never sent, or decodes nothing at all.

The echo is read from the **umsg topics**, not from the sim link's own decode slots. That is the
point: it covers the driver, the device and the publish, so a parser that decodes a frame and then
throws the fields away still fails the check.

`Position` and `Status.nav_valid` are the **opposite** of a loopback — nothing sent them to the
FC. The bridge compares them against the FDM's own truth and fails the run if altitude, climb
rate or horizontal position drifts past `NAV_*_EPS` in `bridge.py`, or if a sensor was streamed
and its validity bit never appeared. Measured on the hover plan with the sensor noise models on,
the estimate tracks truth to 0.16 m and 0.82 m/s.

Horizontal position also needs `Origin` (`umsg_nav_origin_t`, which nav republishes with every
fix). Nav takes its origin from whichever fix it consumes first, so the bridge cannot work it out
from what it sent, and without it truth cannot be put in the FC's frame. `Attitude.mixer_sat` is
the OR of every `actuator.outputs` saturation mask since the last `Attitude`; the bridge reports
how many airborne frames had any set.

`Attitude.setpoint_euler` is `attitude.setpoint` as Euler degrees, in the same form as `euler`.
The bridge prints it as `sp=` and writes it to the `--gate-trace` CSV as
`sp_roll,sp_pitch,sp_yaw`, so attitude tracking (estimate against setpoint) can be plotted apart
from the stick shaping.

### Reading the heartbeat

The firmware logs only on events, so once it has booted the log goes quiet, and a healthy idle FC
looks the same as a hung one. Telemetry sends a `Heartbeat` every 5 s to tell them apart. It
carries copies of the latest `Status` and `Power`, so one beat reads alone, and the host prints it
as one line (`format_heartbeat` in `link/telemetry.py`), in `bridge.log`, `bench log` and the GUI
console:

```
HB up=10s heap=10824 idle=89% armed=0 mode=0 nav_valid=0x9 | hz imu=800 mag=100 baro=50 gps=0 rc=50
nav=800 pos=100 guid=800 mis=50 ctl=800 | gps sats=0 | rc link=0 | batt present=1 12340mV 850mA
ext5v_fault=0 | ctl init=0xf motors=disarmed mot_wr=0 srv_wr=0 sat=0x0
```

**Liveness comes from publish rates, not from tasks reporting on themselves.** Every task that
matters publishes once per loop, so the `hz` block is each task's loop rate. A task that stalled, or
suspended itself after a failed init, reads 0 Hz. The rates come from umsg's per-topic publish
counter (`umsg_<topic>_count()`), divided by the time that actually elapsed since the last
`Heartbeat`. The beat arriving on time proves only that the scheduler is not saturated, because
`gcstx` runs at the lowest priority.

| Field | Meaning |
|---|---|
| `up`, `heap` | Uptime in s; free heap in bytes. `heap_1` never frees, so this is also the low-water mark |
| `idle` | The idle task's share of the CPU over the last beat: the headroom. FreeRTOS run-time stats, clocked by TIM2 (1 MHz) |
| `armed`, `mode` | `armed` from the beat's `Status`; `mode` is `mission.state.mode`, the `umsg_mission_mode_t` value |
| `nav_valid` | From the beat's `Status`: `nav.attitude.valid \| nav.position.valid`, the NAV_VALID bits below (`0x9` = attitude + baro altitude) |
| `hz ...` | Publish rate per topic: imu 800, mag 100, baro 50, gps 10, rc 50, nav/guid 800, pos 100, mis 50, ctl 800 nominal. The SIL streams the IMU at 400 (bridge `--rate`), so imu/nav/guid/ctl read 400 there |
| `gps sats` | The last `GpsFix`'s; 0 is a fix-loss report |
| `rc link` | From the beat's `Status`: `link_ok`, 1 link up, 0 down |
| `batt` | From the beat's `Power`: `present`, bus mV and mA (0 unmonitored), `ext5v_fault` |
| `ctl init` | `CONTROL_INIT_*` bits from `umsg_control_status_t`; see below |
| `motors` | `disarmed` / `arming` (ESC handshake in progress) / `armed` |
| `mot_wr`, `srv_wr` | Successful motor / servo writes per second; ~800 each when armed, 0 when disarmed |
| `sat` | The `MIXER_SAT_HIGH/LOW` axis mask the mixer scaled back, ORed since the last beat |

`ctl init` is a bitmask that `Control_Init` builds as each step succeeds: `0x1` motors, `0x2`
servos, `0x4` mixer, `0x8` pid. `0xf` is fully initialized. `Control_Init` stops at the first
failure, so the first clear bit is the step that failed, and every bit above it is clear because
that step never ran. A failed servo init reads `0x1`.

### The status LEDs

`Leds_Task` (`tasks/leds/leds.c`) drives the board's LEDs (`devices/led.h`, by colour; V4 has
them, V1 and nucleo declare none), every 125 ms. It is a task of its own, at the lowest priority,
so a frozen pattern means only that the scheduler is starved:

| LED | Off | Blinking | Solid |
|---|---|---|---|
| green | - | 1 Hz: disarmed, not ready to arm; 4 Hz: ready (`mission.state.arm_ready`) | armed |
| blue | no GPS fix | 1 Hz: a fix Nav does not use (2D, or past its accuracy gate) | `NAV_VALID_POSITION` |
| red | healthy | 2 Hz: a declared sensor published nothing for 1 s, the RC link is down, or +5V_EXT is overloaded | the MCU reset itself through a critical error or fault since power-on (`CriticalErrorRecorded()`) |

Red blinks briefly at boot while the IMU resets and self-calibrates.

Blind spots:
- **`gps=0` is ambiguous.** The GPS task publishes only while it has a fix, so 0 Hz means either no
  lock or no GPS at all.
- **Write counts mean "commanded", not "moving".** DShot telemetry is off and servo PWM is
  open-loop, so nothing confirms that a motor spins or a servo moves. `mot_wr` stalling while
  `motors=armed` does reliably mean the ESCs are not being driven.
- **The first beat under-reads** the IMU chain (imu/nav/guid), because the IMU spends part of the
  first 5 s in reset and self-calibration.
- **The status command's beat covers a short window.** It counts from the last beat, so a
  `status` sent soon after one gives coarse rates.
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
- **Mission task** → driven by `rc.manual`, which publishes at 50 Hz

### Data-ready interrupts

The IMU, mag and baro tasks all wait on their part's data-ready pin rather than polling, so each
runs at the rate the part actually produces samples: BMI323 800 Hz (its FIFO watermark, every 4
frames of 3.2 kHz), MMC5983 100 Hz, BMP390 50 Hz.
GPS waits the same way but on its UART RX ISR, one signal per completed UBX frame (10/s). RC still polls at 50 Hz.

The wait is `ulTaskNotifyTake (pdTRUE, <timeout>)`, **never `portMAX_DELAY`**. The timeout is the
old poll period, so a board or an emulator that never toggles the pin degrades to exactly the
previous polling behaviour instead of stalling with no fault. Keep it that way — a missed edge on
an interrupt-only sensor task is silent.

Nothing below `tasks/` knows about FreeRTOS. A task passes a `DataReadySignal_t`
(`drivers/device.h`) into `<Sensor>_Init()`; the backend calls `Exti_RegisterDataReady()`
(`drivers/io/exti.h`) with its `SerialDeviceDesc_t`'s data-ready pin, and the ISR calls back
through `Notify`. A NULL signal means "poll", and the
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
| `umsg_rate.h` | `umsg_rate_gyro_t` | `timestamp_us`, `xyz_dps[3]` (deg/s, through a `CFG_GYRO_LPF_HZ` PT1, 150 Hz, stepped per 3.2 kHz FIFO frame; the newest output) |
| `umsg_sensors.h` | `umsg_sensors_imu_t` | `timestamp_us`, `gyro[3]` (deg/s), `accel[3]` (m/s²), each the mean of the FIFO batch, otherwise unfiltered, `temperature` |
| `umsg_sensors.h` | `umsg_sensors_mag_t` | `timestamp_us`, `field[3]` (uT, body frame, hard/soft-iron calibrated), `raw[3]` (the same before the calibration, for `MagRaw`) |
| `umsg_sensors.h` | `umsg_sensors_baro_t` | `timestamp_us`, `pressure`, `temperature` |
| `umsg_sensors.h` | `umsg_sensors_gps_t` | `timestamp_us`, `lat`, `lon` (double, degrees), `alt` (m MSL), `vel_ned[3]` (m/s), `h_acc`, `v_acc` (m, receiver 1-sigma), `fix_type`, `sats` |
| `umsg_power.h` | `umsg_power_battery_t` | `timestamp_us`, `bus_v`, `current_a` (INA226; 0 unmonitored), `monitored`, `present` (battery connected; always 1 unmonitored), `ext5v_fault` |
| `umsg_rc.h` | `umsg_rc_manual_t` | `roll`, `pitch`, `yaw` (−1..1, pitch positive = stick back), `throttle` (0..1), `arm_switch` (AUX1, latched with hysteresis), `link_ok` (from `Rx_IsLinkUp()`, reported only) |
| `umsg_nav.h` | `umsg_nav_attitude_t` | `timestamp_us`, `quat[4]` (body->NED, `q1` = w), `accel_residual_deg`, `valid` (`NAV_VALID_ATTITUDE`). No Euler angles: `Quat_ToEulerDeg()` (`common/maths.h`) where one is wanted |
| `umsg_nav.h` | `umsg_nav_position_t` | `timestamp_us`, `pos_ned[3]`, `vel_ned[3]` (m, m/s, NED), `valid` (the position, velocity and baro bits) |
| `umsg_mission.h` | `umsg_mission_state_t` | `mode` (`eMissionMode_t`), `target_pos[3]`, `target_heading`, `armed`, `arm_ready` (an arm request would be accepted now; 0 while armed) |
| `umsg_attitude.h` | `umsg_attitude_setpoint_t` | `quat[4]` (desired body->NED: stick roll/pitch plus the held heading), `yaw_rate_rads` (feedforward, the rate the heading target walks at), `thrust` (0..1, altitude loop already closed), `landed` (on the gear since arming; see below) |
| `umsg_rate.h` | `umsg_rate_setpoint_t` | `xyz_rads[3]` (rad/s), `thrust` (0..1, passed through to the mixer), `landed` (passed through; Control holds the rate integrators) |
| `umsg_control.h` | `umsg_control_status_t` | `init_ok` (`CONTROL_INIT_*` bits), `motor_state` (disarmed/arming/armed), `motor_writes`, `servo_writes` (running totals of successful writes) |
| `umsg_control.h` | `umsg_control_rate_loop_t` | `timestamp_us`, per axis `setpoint_dps`, `gyro_dps`, `p`, `i`, `d` (signed contributions), `output` (`p + i + d`, clipped): one rate-PID step; `RateLoop` carries one axis of it |
| `umsg_gcs.h` | `umsg_gcs_stream_t` | `msg_id`, `hz`, `reset`, `axis`: a stream command, from `command.c` to `telemetry.c` |
| `umsg_actuator.h` | `umsg_actuator_outputs_t` | `timestamp_us`, `motor[2]` (0..1), `servo_us[2]`, `saturation` (`MIXER_SAT_*` mask) - what reached the hardware this loop, for telemetry |

### Unit conventions

- **Gyro rates in `umsg_rate_gyro_t` and `umsg_sensors_imu_t`**: degrees/second — matches the IMU driver and Madgwick filter input.
- **`timestamp_us`** on every sensor message: `GetMicroseconds()` at the sample, taken in the data-ready ISR (frame end for GPS), or at the read on the timeout path. Consumers take `dt` from it, never from when they received the message. It wraps every ~71 min; difference it unsigned, or signed when two stamps can arrive out of order.
- **Two gyro topics, on purpose**: `rate.gyro` is what the rate loop closes on and is where rate-loop filtering belongs; `sensors.imu` stays wideband for Nav.
- **Every integrator is held at zero on the gear.** The altitude loop treats the vehicle as
  landed from arming until its altitude estimate is `CFG_TAKEOFF_ALT_M` (0.5 m) above where it
  armed, then airborne until disarmed. Takeoff only: a touchdown detector could misread a
  low-thrust descent and drop every integrator mid-air, and disarming resets them after a
  landing. While landed the throttle integrator and, through `landed` on `attitude.setpoint` and
  `rate.setpoint`, the roll/pitch/yaw rate integrators are frozen by setting both
  `limitHigh` and `limitLow`; P and D still act. Until the stick walks the altitude target
  above the ground, thrust idles: holding there with the integrator frozen leaves the hover
  feedforward uncorrected, and in the SIL that floated the vehicle 0.3 m off its gear while still
  "landed". The target is pinned at the ground, so stick-down cannot walk it underneath. Without an altitude estimate nothing can see the takeoff, so `landed` is 0 and the
  integrators run as before. Found in the SIL: doublets on the gear left the rate integrators
  charged, and the lopsided, tilted thrust they held after the sticks centred turned the vehicle
  6 deg on its gear.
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

### NAV_VALID bits (`nav.attitude.valid`, `nav.position.valid`)

Generated into `msgs/umsg/umsg_nav.h` from the `valid` enum in
`msgs/umsg/defs/nav.json` — edit the JSON and regenerate, not the header:

| Bit | Macro | Meaning |
|---|---|---|
| 0 | `NAV_VALID_ATTITUDE` | `nav.attitude.quat` is valid — always set when IMU is running |
| 1 | `NAV_VALID_POSITION` | `pos_ned[0..1]` (horizontal) is valid — set while GPS has a fix |
| 2 | `NAV_VALID_VELOCITY` | `vel_ned[0..1]` (horizontal) is valid — set while GPS has a fix |
| 3 | `NAV_VALID_BARO_ALT` | `pos_ned[2]`, `vel_ned[2]` (vertical) are valid — set once the baro datum is taken |

The flags split by sensor, not by vector: baro owns the vertical and GPS the horizontal, and either
can be valid without the other (`nav.c`, where `pos.valid` is built). Bit 0 travels on
`nav.attitude` and bits 1-3 on `nav.position`, so OR the two for the full picture.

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
  channels keep their last values and the vehicle keeps flying them. Choosing an action is open
- **GPS altitude only trims the baro** - it bounds the baro's slow drift through `BaroOffset_t`,
  but is not a vertical measurement in its own right, so a failed baro still has no cross-check.
  A GPS dropout freezes the offset at its last value
- **Autonomous guidance modes** — `guidance.c` implements the single altitude-hold/attitude mode only; `POSITION_HOLD`, `WAYPOINT` and `RTL` are enumerated but unwired
- **Gyro bias in the rate loop** — Madgwick's learned bias corrects attitude only. Heading hold now
  keeps yaw from turning at the bias (0.065 → 0.005 °/s in the SIL), but the rate loop still
  closes on the biased gyro. Deferred until hardware logs show the real residual bias. Tried in
  the SIL first: subtracting it on roll and pitch coupled Nav's bias learner
  to the vehicle and tripled pitch scatter in a long hover; yaw only removed the drift and moved
  nothing else. Start from yaw only (KnownIssues §1.23)
- **PID gain tuning** — gains come from `CFG_PID_*` macros in the target config; the rate loop is wired but untested

---

## Core Loop Notes

- `GetMicroseconds()` is available everywhere via `core/core_shared.h` for dt calculation
- `portMAX_DELAY` requires `#include "FreeRTOS.h"` (include path provided by CMake via `FREERTOS_ROOT/include`)
- Armed state for motor output comes from `control.c`'s cached `umsg_mission_state_t` subscription, not from the old `Fc_IsArmed()` / `g_Flight.isArmed`
- The old `fj_task.c` / `scheduler.c` loop is being replaced entirely — do not add new work there
