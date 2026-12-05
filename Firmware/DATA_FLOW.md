# Firmware Data Flow: Sensors and RC to Motors and Servos

This page follows every sensor sample and every RC frame through the filters and transformations that turn them into motor and servo commands. It was written from the code as of 2026-11-27. File references are relative to `Firmware/`.

Numeric gains and limits are the current values in `target/cfgs/cfg.h` and the driver headers. They are given so the diagrams are concrete, and they will drift as the code is tuned. When the two disagree, the code is right.

**Contents**

1. [System overview](#1-system-overview)
2. [Sensor front-ends](#2-sensor-front-ends): IMU, mag, baro, GPS
3. [RC input](#3-rc-input)
4. [Navigation](#4-navigation-tasksnavnavc): attitude, vertical, horizontal
5. [Mission and arming](#5-mission-and-arming-tasksmissionmissionc)
6. [Guidance](#6-guidance-tasksguidanceguidancec)
7. [Control](#7-control-taskscontrolcontrolc)
8. [Mixer and actuator outputs](#8-mixer-and-actuator-outputs-taskscontrolmixerc)
9. [Units and rates at each hop](#9-units-and-rates-at-each-hop)
10. [Gaps and observations](#10-gaps-and-observations)

---

## 1. System overview

Each box is a FreeRTOS task, and all of them run on CM7. Solid edges are umsg topics. The edge into Control is a direct function call into the mixer and drivers, not a topic.

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        BMI["BMI323 IMU<br/>SPI, drdy PC5"]
        MMC["MMC5983 mag<br/>SPI5, drdy PF3"]
        BMP["BMP390 baro<br/>SPI5, drdy PF10"]
        GPSR["BN-880 GPS<br/>UART 9600, NMEA"]
        CRSFR["CRSF receiver<br/>UART 416666"]
    end

    subgraph SENS["Sensor tasks"]
        IMU_T["Imu_Task<br/>800 Hz"]
        MAG_T["Mag_Task<br/>100 Hz"]
        BARO_T["Baro_Task<br/>50 Hz"]
        GPS_T["Gps_Task<br/>~10 Hz fixes"]
        RC_T["Rc_Task<br/>50 Hz poll"]
    end

    NAV["Nav_Task<br/>800 Hz, blocks on IMU"]
    MIS["Mission_Task<br/>~50 Hz, blocks on RC"]
    GUI["Guidance_Task<br/>800 Hz, blocks on nav"]
    CTL["Control_Task<br/>800 Hz, blocks on IMU"]
    SHELL["Shell"]

    subgraph OUT["Actuators"]
        MIX["Mixer<br/>tilt-rotor profile"]
        MOT["2x ESC<br/>DShot bit-bang"]
        SRV["2x tilt servo<br/>50 Hz PWM"]
    end

    BMI --> IMU_T
    MMC --> MAG_T
    BMP --> BARO_T
    GPSR --> GPS_T
    CRSFR --> RC_T

    IMU_T -->|"umsg_sensors_imu_t (raw)"| NAV
    IMU_T -->|"umsg_rate_gyro_t (clock + rate-loop gyro)"| CTL
    MAG_T -->|"umsg_sensors_mag_t"| NAV
    BARO_T -->|"umsg_sensors_baro_t"| NAV
    GPS_T -->|"umsg_sensors_gps_t"| NAV

    RC_T -->|"umsg_rc_input_t"| MIS
    RC_T -->|"umsg_rc_input_t"| GUI
    SHELL -.->|"umsg_arming_request_t"| MIS
    SHELL -.->|"umsg_tune_pid_t"| CTL

    NAV -->|"umsg_nav_state_t"| MIS
    NAV -->|"umsg_nav_state_t"| GUI
    NAV -->|"umsg_nav_state_t"| CTL
    MIS -->|"umsg_mission_state_t"| GUI
    MIS -->|"umsg_mission_state_t"| CTL
    GUI -->|"umsg_guidance_setpoints_t"| CTL

    CTL -->|"pid_data: roll, pitch, yaw, throttle"| MIX
    MIX -->|"motorOutputs 0..1"| MOT
    MIX -->|"servoOutputs in µs"| SRV
```

**How tasks are paced.** Each consumer blocks on one input, and that input sets its rate: IMU drives Nav, and Nav drives Guidance. Every other input is a length-1 queue that the task reads without blocking and caches. Control blocks on `umsg_rate_gyro_t` with a 4 ms timeout, so it runs once per gyro sample at 800 Hz. It uses the latest cached setpoint, nav state and mission state.

**Priorities follow the gyro.** Control (8) sits above Imu_Task (7), and both sit above everything else. Imu_Task publishes `rate.gyro` first, Control preempts it and steps, and only then does `sensors.imu` go out to Nav (5).

**Every sensor message carries `timestamp_us`**, the `GetMicroseconds()` time of the sample. It is taken in the data-ready ISR, or at the end of the sentence for GPS. On the timeout path it is the read time. Nav and Control take every `dt` from these stamps, never from when they happened to receive the message.

---

## 2. Sensor front-ends

### 2.1 IMU: `drivers/imu/bmi323.c` → `devices/imu.c` → `tasks/imu/imu_task.c`

```mermaid
flowchart TD
    DR["BMI323 data-ready on INT1<br/>ISR calls vTaskNotifyGiveFromISR"] --> WAKE["Imu_Task wakes<br/>3 ms fallback timeout"]
    WAKE --> RAW["SPI burst read: raw int16 accel and gyro<br/>accel ±2 g, gyro ±250 °/s, ODR 800 Hz<br/>offsets from on-chip self-calibration at init"]
    RAW --> SCALE["Scale to SI units (bmi323.c)<br/>accel = raw × 2 × 9.81 / 32768 in m/s²<br/>gyro = raw × 250 / 32768 in °/s"]
    SCALE --> NEG["Negate accel, whole vector (imu.c)<br/>the part reports a − g, the project convention is g − a<br/>so level and still reads (0, 0, +9.81)<br/>accel only: a reflection must never reach the gyro"]
    NEG --> ALIGN["Align_Apply: die frame to body FRD<br/>R = Align_Compose(IMU_ALIGN, CFG_BOARD_ALIGN)<br/>flapjack_v1: FLIP_CW0, nucleo: CW0<br/>same R applied to accel and gyro"]
    ALIGN --> LPF["Low-pass stage: TODO, currently pass-through<br/>accelFiltered = accel, gyroFiltered = gyro"]
    LPF --> RPUB[/"umsg_rate_gyro_t, published first<br/>xyz_dps[3] from gyroFiltered, FRD"/]
    RPUB --> PUB[/"umsg_sensors_imu_t<br/>gyro[3] °/s, accel[3] m/s², FRD, unfiltered"/]
```

### 2.2 Magnetometer: `drivers/mag/mmc5983.c` → `devices/mag.c` → `tasks/mag/mag_task.c`

```mermaid
flowchart TD
    DR["MMC5983 MEAS_M_DONE on INT<br/>ISR notifies Mag_Task, 10 ms fallback"] --> RAW["SPI5 read of 7 bytes<br/>reassemble 18-bit unsigned X, Y, Z<br/>bus mutex held for the whole transfer"]
    RAW --> OFF["Remove mid-scale offset: v − 2^17<br/>z is mirrored, because the part's raw axes have det −1"]
    OFF --> NORM["Normalise: divide by 2^17<br/>cfg.normalize = true"]
    NORM --> ALIGN["Align_Apply: die frame to body FRD<br/>R = Align_Compose(MAG_ALIGN, CFG_BOARD_ALIGN)<br/>flapjack_v1: FLIP_CW90<br/>rotation only, no sign flip"]
    ALIGN --> LPF["Low-pass stage: TODO, currently pass-through"]
    LPF --> PUB[/"umsg_sensors_mag_t<br/>field[3], normalised, FRD"/]
```

### 2.3 Barometer: `drivers/baro/bmp390.c` → `devices/baro.c` → `tasks/baro/baro_task.c`

```mermaid
flowchart TD
    DR["BMP390 drdy on INT<br/>ISR notifies Baro_Task, 10 ms fallback"] --> RAW["SPI5 read of raw pressure and temperature<br/>bus mutex shared with the mag"]
    RAW --> TC["BaroCompensateTemperature<br/>Bosch calibration polynomial, gives °C and tLin"]
    TC --> PC["BaroCompensatePressure<br/>polynomial in raw pressure and tLin, gives Pa"]
    PC --> PUB[/"umsg_sensors_baro_t<br/>pressure Pa, temperature °C"/]
```

The baro task publishes pressure, not altitude. Nav does the conversion to altitude, against a datum it takes at boot (see 4.2).

### 2.4 GPS: `drivers/gps/gps.c` → `devices/gps.c` → `tasks/gps/gps_task.c`

```mermaid
flowchart TD
    BYTES["NMEA bytes at 9600 baud<br/>receiver set to 5 Hz, RMC and GGA only"] --> ISR["UART RX ISR assembles one sentence<br/>publishes it under a sequence lock<br/>raises DataReadySignal at end of sentence"]
    ISR --> WAKE["Gps_Task wakes<br/>10 ms fallback timeout"]
    WAKE --> RDY{"Sentence ready?"}
    RDY -->|no| TO
    RDY -->|yes| PARSE["minmea: checksum and parse"]
    PARSE --> TYPE{"Sentence type"}
    TYPE -->|"RMC, status A"| RMC["lat, lon as double degrees<br/>speed = knots × 0.514444, in m/s<br/>course in ° true<br/>fixType at least 2"]
    TYPE -->|"GGA, quality above 0"| GGA["lat, lon, alt in m MSL, sats<br/>fixType = 3"]
    TYPE -->|"void RMC, GGA quality 0,<br/>GSV, GST, other"| NOFIX["not SUCCESS, nothing published"]
    RMC --> PUB[/"umsg_sensors_gps_t<br/>lat, lon, alt, speed, course, fix_type, sats"/]
    GGA --> PUB
    NOFIX --> TO{"Had a fix, and now none<br/>or 2 s since last fix?"}
    TO -->|yes| LOST[/"Republish once with fix_type = 0, sats = 0<br/>position held at last value"/]
```

---

## 3. RC input

`drivers/rx/crsf.c` → `drivers/rx/rx.c` → `tasks/rc/rc.c`

```mermaid
flowchart TD
    BYTES["CRSF bytes at 416666 baud<br/>UART RX ISR at priority 4, FIFO on"] --> ASM["Crsf_DataReceivedHandler_<br/>append to s_CrsfFrame<br/>resync if a frame takes more than 3072 µs"]
    ASM -->|"length + 2 bytes received"| SEQ["Copy into s_LatestFrame<br/>under a sequence lock"]
    SEQ --> POLL["Rc_Task every 20 ms<br/>Rx_Update calls Crsf_ProcessFrame"]
    POLL --> CHK{"Unconsumed frame?<br/>length within bounds?<br/>CRC8 matches?<br/>type is RC_CHANNELS?"}
    CHK -->|"no: the usual case"| HOLD["Channels keep their last values<br/>defaults: 1500 µs, throttle 1000 µs"]
    CHK -->|yes| UNPACK["Unpack 16 × 11-bit channels"]
    UNPACK --> MAP["Crsf_MapChannel<br/>clamp to 192..1792 ticks<br/>map linearly onto 1000..2000 µs"]
    MAP --> STORE["g_Rx.channels[16]<br/>usLastFrameTime = now"]
    STORE --> LINK
    HOLD --> LINK{"A good frame in the last 1 s?<br/>RX_LINK_TIMEOUT_US"}
    LINK --> PUB[/"umsg_rc_input_t, published every 20 ms<br/>channels[16] µs, link_quality 100 or 0, rssi always 0"/]
```

Channel indices from `drivers/rx/rx.h`: 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 AUX1 (arm), 5 AUX2 (unused).

`Rc_Task` publishes on its own 50 Hz clock even when no frame arrived. A dead link sends no frames, so without that clock a lost link would look the same as a quiet one. When the link drops, `link_quality` reads 0, but nothing downstream acts on it yet (see section 10).

---

## 4. Navigation: `tasks/nav/nav.c`

`Nav_Update` blocks on the IMU, so it runs at 800 Hz. Each iteration does the steps below in order. The baro and GPS corrections run only on iterations where a new sample arrived on their depth-1 queues. Re-applying an old sample would multiply the effective gain.

```mermaid
flowchart LR
    IMU[/"imu: accel, gyro"/] --> A1["Horizontal accel in NED<br/>uses q from the previous iteration"]
    IMU --> A2["Translation removal and Madgwick<br/>produces the new q"]
    MAG[/"mag, if a new sample arrived"/] --> A2
    A1 --> H["Horizontal filter<br/>predict, then GPS correct"]
    A2 --> V["Vertical filter<br/>predict, then baro correct"]
    BARO[/"baro, new sample only"/] --> V
    GPS[/"gps, new sample only"/] --> H
    H -.->|"transAccel from GPS velocity"| A2
    A2 --> OUT[/"umsg_nav_state_t"/]
    V --> OUT
    H --> OUT
```

### 4.1 Attitude: GPS-aided Madgwick (`common/filter.c`)

```mermaid
flowchart TD
    IMU[/"umsg_sensors_imu_t, blocking"/] --> DT["dt = timestamp_us − last<br/>the first sample only seeds the timestamp"]
    IMU --> ACC["accel, raw, FRD"]
    IMU --> GYR["gyro °/s"]

    ACC --> GATE{"Nav_HorizAidValid<br/>GPS fix younger than 500 ms<br/>a velocity rate has been computed<br/>filtered ground speed ≥ 1 m/s<br/>abs(transAccel N, E) ≤ 8 m/s²"}
    TA["transAccel N, E<br/>(section 4.3)"] --> GATE
    GATE -->|yes| RT["Nav_RemoveTranslation<br/>accelFilt = accel + Rᵀ·(aN, aE, 0)<br/>accelTrust = 1.0"]
    GATE -->|no| UT["accelFilt = accel<br/>accelTrust = 0.5"]

    RT --> SEL{"New mag sample<br/>this iteration?"}
    UT --> SEL
    GYR --> SEL
    MAG[/"umsg_sensors_mag_t, non-blocking"/] --> SEL

    SEL -->|"no, about 3 of 4 iterations"| M6["6DOF update<br/>ω = gyro in rad/s − learned gyro bias<br/>β_eff = β × accelTrust<br/>if abs(accel) is outside 0.9..1.1 g then β_eff = 0<br/>gradient step on the gravity objective<br/>q += (q̇_gyro − β_eff·∇f)·dt, then normalise"]
    SEL -->|"yes, 100 Hz"| M9["9DOF update<br/>normalise accel and mag<br/>accel rows f1..f3 × accelTrust<br/>if abs(accel) is outside 0.9..1.1 g then β = 0<br/>gyro bias += ζ·ω_err·dt<br/>q += (q̇_gyro − β·∇f)·dt, then normalise<br/>update Earth-field reference bx, bz"]

    M6 --> Q["qEst (w, x, y, z), body to NED"]
    M9 --> Q
    Q --> EUL["QuatToEuler: ZYX roll, pitch, yaw in °"]
    Q --> RES["accel_residual_deg<br/>angle between accelFilt and the estimated down axis"]
```

Gains: β = √(3/4) × 1.4 °/s in rad/s, from `CFG_GYRO_MEASURE_ERROR_DEGS`. ζ = √(3/4) × 0.2 °/s in rad/s, from `CFG_GYRO_MEASURE_DRIFT_DEGS`.

### 4.2 Vertical: baro plus accel, third-order complementary filter

```mermaid
flowchart TD
    Q["qEst after this iteration's Madgwick update"] --> VA
    ACC["accel, raw FRD, not translation-corrected"] --> VA["Nav_VerticalAccelUp<br/>fDown = row 3 of R(q) · accel<br/>accelUp = fDown − 9.80665"]
    VA --> GD{"Datum taken?"}
    GD -->|yes| PR["AltitudeFilter_Predict at 800 Hz<br/>a = accelUp − bias<br/>alt += vz·dt + ½·a·dt²<br/>vz += a·dt"]
    GD -->|no| SKIP["skip predict"]

    BARO[/"umsg_sensors_baro_t<br/>depth 1, new sample only"/] --> DQ{"Datum taken?"}
    DQ -->|"no: first 50 samples, about 1 s"| AVG["Average P and T<br/>refPressurePa, refTempC<br/>then set haveDatum"]
    DQ -->|yes| HYP["Baro_PressureToAltitude<br/>h = (refTempC + 273.15)/0.0065 × (1 − (P/P0)^(1/5.255))<br/>height above the boot location"]
    HYP --> CO["AltitudeFilter_Correct at about 50 Hz<br/>dt = time since the last baro sample<br/>e = h − alt<br/>alt += 3.0·e·dt, vz += 3.0·e·dt<br/>bias −= 1.0·e·dt, clamped to ±2 m/s²"]

    PR --> ST["alt and vz, up positive"]
    CO --> ST
    ST --> OUT["pos_ned[2] = −alt<br/>vel_ned[2] = −vz<br/>alt = alt"]
```

### 4.3 Horizontal: GPS plus accel, and the translational acceleration that aids attitude

```mermaid
flowchart TD
    Q0["qEst from the PREVIOUS iteration"] --> HAN
    ACC["accel, raw FRD"] --> HAN["Nav_HorizontalAccelNed<br/>rows 1 and 2 of R(q) · accel, negated<br/>gives accelNed N, E"]
    HAN --> HP["HorizontalFilter_Predict at 800 Hz, always runs<br/>a = accelNed − bias<br/>pos += vel·dt + ½·a·dt²<br/>vel += a·dt"]

    GPS[/"umsg_sensors_gps_t<br/>depth 1, new sample only"/] --> FX{"fix_type ≥ 2?"}
    FX -->|no| LOST["haveFix = false<br/>haveVelRate = false<br/>the origin is kept"]
    FX -->|yes| ORG{"Origin set?"}
    ORG -->|no| SETO["Origin = this fix's lat, lon<br/>store cos(lat0), never re-derived"]
    ORG -->|yes| PROJ
    SETO --> PROJ["Flat-earth projection<br/>N = Δlat in rad × 6371000<br/>E = Δlon in rad × 6371000 × cos(lat0)"]
    FX -->|yes| GV["velocity N = speed·cos(course)<br/>velocity E = speed·sin(course)"]

    PROJ --> HF{"Was there a fix before this one?"}
    GV --> HF
    HF -->|yes| HC["HorizontalFilter_Correct<br/>dt = time since the last fix<br/>pos += 0.5·(posGps − pos)·dt<br/>vel += 1.0·(velGps − vel)·dt<br/>bias −= 0.25·velErr·dt, clamped to ±5 m/s²"]
    HF -->|"no: first fix after boot or a dropout"| ADOPT["Adopt the GPS position and velocity directly"]

    GV --> VM{"Did the velocity change?<br/>only RMC carries velocity, at 5 Hz"}
    VM -->|yes| DV["Δvel / Δt between velocity updates"]
    DV --> LPF["PT1 low-pass, fc = 0.5 Hz<br/>gives transAccel N, E"]
    LPF -.->|"aids attitude (4.1)"| RT["Nav_RemoveTranslation"]

    HP --> OUT["pos_ned[0..1], vel_ned[0..1]"]
    HC --> OUT
    ADOPT --> OUT
```

### 4.4 Validity bits on `umsg_nav_state_t.valid`

```mermaid
flowchart LR
    ALW["IMU running"] -->|"always"| B0["NAV_VALID_ATTITUDE<br/>quat, euler"]
    DAT["haveDatum"] --> B3["NAV_VALID_BARO_ALT<br/>alt, pos_ned[2], vel_ned[2]"]
    FIX["haveFix"] --> B1["NAV_VALID_POSITION<br/>pos_ned[0..1]"]
    FIX --> B2["NAV_VALID_VELOCITY<br/>vel_ned[0..1]"]
```

The rate loop reads `xyz_dps[]` from its own `umsg_rate_gyro_t` subscription, in °/s, not from nav. Today that is the aligned gyro with no filtering and no bias removal, because the IMU low-pass is still a pass-through. The Madgwick bias estimate is not applied to it.

---

## 5. Mission and arming: `tasks/mission/mission.c`

Mission doesn't transform any flight data. It produces the `armed` flag that gates everything in Control.

```mermaid
flowchart TD
    RC[/"umsg_rc_input_t<br/>blocks for up to 20 ms"/] --> AUX{"AUX1, channel index 4"}
    AUX -->|"rises above 1750 µs"| PEND["rcArmPending = true<br/>stays set while the switch is held up"]
    AUX -->|"falls below 1250 µs"| DIS["Disarm"]
    SH[/"umsg_arming_request_t from the shell"/] -->|"arm = 1"| REQ
    SH -->|"arm = 0"| DIS
    PEND --> REQ["Arm requested"]

    NAV[/"umsg_nav_state_t, cached"/] --> SET["Settle tracker<br/>every Euler axis within 1° of a reference<br/>any excursion restarts the clock"]
    REQ --> BLK{"Blockers<br/>NAV_VALID_ATTITUDE set?<br/>attitude settled for 3 s?<br/>throttle ≤ 1100 µs?"}
    SET --> BLK
    RC --> BLK
    BLK -->|clear| ARM["armed = 1"]
    BLK -->|blocked| WAIT["Log the reason once<br/>an RC request stays pending, a shell request is dropped"]

    ARM --> OUT[/"umsg_mission_state_t<br/>mode = ALTITUDE_HOLD always<br/>armed"/]
    DIS --> OUT
```

---

## 6. Guidance: `tasks/guidance/guidance.c`

Guidance blocks on nav, so it runs at 800 Hz. It reads RC and mission from cache. `dt` is clipped to the range 0.5 to 20 ms.

```mermaid
flowchart TD
    RC[/"rc channels in µs, cached"/] --> NORM["Normalise the sticks<br/>roll = (ch0 − 1500)/500<br/>pitch = (1500 − ch1)/500, reversed so stick forward is nose down<br/>yaw = (ch3 − 1500)/500<br/>throt = (ch2 − 1000)/1000, range 0..1"]
    NAV[/"umsg_nav_state_t, blocking"/] --> VA{"NAV_VALID_ATTITUDE?"}

    NORM --> VA
    VA -->|yes| ANG["Angle command<br/>rollCmd = roll × 30°, pitchCmd = pitch × 30°<br/>clamp the (roll, pitch) vector length to 30°"]
    ANG --> OUTER["Outer P loop on angle<br/>err = cmd − nav.euler<br/>w_roll = 4.0·err, w_pitch = 2.0·err, in °/s<br/>convert to rad/s, clip to ±π"]
    VA -->|"no: degraded"| RATEF["Rate fallback<br/>w_roll, w_pitch = stick × π rad/s"]
    NORM --> YAW["w_yaw = yaw × π rad/s<br/>yaw is always a rate command"]

    NAV --> AH{"NAV_VALID_BARO_ALT?"}
    NORM --> AH
    AH -->|yes| ARMD{"Armed?"}
    MIS[/"mission.armed, cached"/] --> ARMD
    ARMD -->|"no, or first entry into the mode"| CAP["altTarget = current alt<br/>re-captured every iteration while disarmed"]
    ARMD -->|yes| WALK["climbCmd = (throt − 0.5) × 2, deadband ±0.05<br/>climb_rate = climbCmd × 1.0 m/s<br/>altTarget += climb_rate · dt"]
    CAP --> AHOUT["vel_b[2] = altTarget in m<br/>climb_rate = 0 when disarmed"]
    WALK --> AHOUT
    AH -->|"no: degraded"| PASS["Passthrough<br/>vel_b[2] = throt, range 0..1<br/>climb_rate = 0"]

    OUTER --> SP[/"umsg_guidance_setpoints_t<br/>w[3] rad/s, vel_b[2], climb_rate, quat = identity"/]
    RATEF --> SP
    YAW --> SP
    AHOUT --> SP
    PASS --> SP
```

`vel_b[2]` has two meanings. With a baro altitude it is a target altitude in metres. Without one it is a raw 0..1 throttle. Control checks `NAV_VALID_BARO_ALT` itself to decide which meaning applies.

---

## 7. Control: `tasks/control/control.c`

Control blocks on `umsg_rate_gyro_t` (4 ms timeout), so it runs at 800 Hz. The PIDs and mixer step only on a fresh sample. A timeout, which means the IMU has stalled, resends the last motor and servo command so the ESC keeps getting frames, and `dt` is not taken, so the next fresh sample covers the whole gap. `dt` comes from the sample's `timestamp_us` and is clipped to the range 0.5 to 20 ms.

```mermaid
flowchart TD
    SP[/"guidance setpoints, cached"/]
    GYRO[/"umsg_rate_gyro_t, blocking"/]
    NAV[/"nav state, cached"/]
    MIS[/"mission state, cached"/]
    TUNE[/"umsg_tune_pid_t"/] -.->|"live gain edits, applied even when disarmed"| PIDS

    MIS --> AG{"mission.armed<br/>and the ESC handshake is done?"}
    AG -->|"armed, ESC not ready"| HS["Motors_Arm: one zero-throttle DShot frame per loop"]
    AG -->|no| RST["Reset every PID axis<br/>write no actuators<br/>return"]
    HS --> RST
    AG -->|yes| PIDS

    subgraph PIDS["Rate loop, 3 axes"]
        TGT["target = RAD2DEG(sp.w[i]) in °/s"] --> RPID["Pid_UpdateAxis(current = gyro.xyz_dps[i], target)<br/>roll: P 1.11e-3, I 1.67e-3, D 2.78e-5<br/>pitch: same as roll<br/>yaw: P 1.67e-3, I 2.78e-4, D 8.3e-7"]
    end
    SP --> TGT
    GYRO -->|"xyz_dps °/s"| RPID
    RPID --> PD_RPY["pid_data roll, pitch, yaw<br/>each in −1..+1"]

    NAV --> AHC{"NAV_VALID_BARO_ALT?"}
    AHC -->|"yes, and on entry or on arming: reset throttle PID"| APID["Throttle PID<br/>current = −pos_ned[2], target = sp.vel_b[2]<br/>P 0.50, I 0.20, D 0"]
    APID --> DAMP["Vertical damping<br/>trim −= 0.5 × (vz − sp.climb_rate)"]
    DAMP --> TILT["Hover feedforward and tilt compensation<br/>cosTilt = 1 − 2(q2² + q3²), floored at 0.5<br/>thr = (0.50 + trim) / cosTilt<br/>clip to 0..1"]
    AHC -->|no| PTH["thr = sp.vel_b[2], passthrough"]
    TILT --> PD_T["pid_data throttle, 0..1"]
    PTH --> PD_T

    PD_RPY --> MIXER["Mixer_MixMotors and Mixer_MixServos<br/>then Servos_Write and Motors_Write"]
    PD_T --> MIXER
```

### 7.1 Inside `Pid_UpdateAxis` (`common/pid.c`)

```mermaid
flowchart LR
    T["target"] --> E["error = target − current"]
    C["current"] --> E
    E --> P["P × error"]
    E --> AW{"Is the provisional output<br/>already at ±1, with this error<br/>pushing it further out?"}
    AW -->|no| INT["integral += error × dt"]
    AW -->|yes| HOLD["Hold the integral<br/>conditional-integration anti-windup"]
    INT --> IC["iTerm = I × integral<br/>clamp to ±0.3, then back-calculate the integral"]
    HOLD --> IC
    C --> DLPF["PT1 low-pass on the measurement, 60 Hz"]
    DLPF --> DER["derivative = Δ filtered / dt<br/>zero on the first sample after a reset"]
    DER --> D["− D × derivative"]
    P --> SUM["Sum, clip to −1..+1"]
    IC --> SUM
    D --> SUM
    SUM --> OUT["normalised command"]
```

If `dt` is 0 or NaN, the function returns `clip(P·error + I·integral)` and leaves the state alone.

---

## 8. Mixer and actuator outputs: `tasks/control/mixer.c`

`Mixer_Init` hardcodes the profile to `eMIXER_PROFILE_TILT_ROTOR`, a twin tilt-rotor. Roll comes from differential thrust. Yaw comes from differential tilt. Pitch comes from collective tilt.

| Output | throttle | roll | pitch | yaw |
|---|---|---|---|---|
| Motor left | 1.0 | +1.0 | 0 | 0 |
| Motor right | 1.0 | −1.0 | 0 | 0 |
| Servo left (tilt) | – | – | −1.0 | +1.0 |
| Servo right (tilt) | – | – | −1.0 | −1.0 |

### 8.1 Motors: mixer, then DShot

```mermaid
flowchart TD
    PD["pid_data: R, P, Y, T"] --> COL["collective_i = throttle_i·T + pitch_i·abs(P)<br/>tilt profile: equals T, because pitch weights are 0"]
    PD --> DIF["differential_i = roll_i·R + yaw_i·Y<br/>tilt profile: left +R, right −R"]
    DIF --> RNG{"Is the differential range wider<br/>than the band 1.00 − 0.05?"}
    RNG -->|yes| SCL["Scale the differential by band / range<br/>every motor loses the same share of authority"]
    RNG -->|no| MX
    SCL --> MX["mixed_i = collective_i + scale·differential_i"]
    COL --> MX
    MX --> OFF["Shift all motors by one common offset<br/>first so max ≤ 1.00, then so min ≥ 0.05<br/>this spends collective and keeps the differential"]
    OFF --> CLIP["Clip each motor to 0.05..1.00"]
    CLIP --> MO["g_Mixer.motorOutputs[i]"]
    MO --> ARMCHK{"Motors_Write: s_motors.armed?"}
    ARMCHK -->|yes| DW["Dshot_Write<br/>clip to 0.05..1.00<br/>value = 48 + thr × 1999, giving 147..2047"]
    DW --> PKT["DShotPreparePacket<br/>value 11 bits, telemetry bit = 0<br/>4-bit XOR-of-nibbles checksum"]
    PKT --> BB["DShotBB_Write<br/>build GPIO BSRR set and clear buffer for every motor pin<br/>TIM6 update triggers DMA to BSRR"]
    BB --> ESC["ESCs"]
```

### 8.2 Servos: mixer, then PWM

```mermaid
flowchart TD
    PD["pid_data: R, P, Y, T"] --> SUM["Weighted sum per servo<br/>left = −1·P + 1·Y<br/>right = −1·P − 1·Y<br/>servo IDs past BRD_SERVO_COUNT are dropped"]
    SUM --> MAX["maxAbs = largest abs(servo) across all servos"]
    MAX --> LIM{"maxAbs above the 0.3333 travel limit?"}
    LIM -->|yes| SC["Scale every servo by 0.3333 / maxAbs<br/>keeps the pitch-to-yaw ratio intact"]
    LIM -->|no| SC1["scale = 1"]
    SC --> CL["Clip to ±0.3333<br/>a NaN guard, not the desaturation step"]
    SC1 --> CL
    CL --> US["µs = 1500 + travel × 1000<br/>clip to 500..2500<br/>effective range 1167..1833 µs"]
    US --> PWM["Pwm_Write<br/>timer compare register = µs<br/>20 ms period, 50 Hz"]
    PWM --> SERVO["Tilt servos"]
```

In the SIL build, `drivers/servo/sim.c` and `drivers/motor/sim.c` replace the PWM and DShot back-ends and send the same values over the sim link.

---

## 9. Units and rates at each hop

| Hop | Rate | Signal | Units and frame |
|---|---|---|---|
| BMI323 → `umsg_rate_gyro_t` | 800 Hz (drdy) | xyz_dps | °/s, body FRD, rate-loop filtered (pass-through today) |
| BMI323 → `umsg_sensors_imu_t` | 800 Hz (drdy) | accel, gyro | m/s² (g − a convention), °/s, body FRD, unfiltered |
| MMC5983 → `umsg_sensors_mag_t` | 100 Hz (drdy) | field | normalised to ±1, body FRD |
| BMP390 → `umsg_sensors_baro_t` | 50 Hz (drdy) | pressure, temperature | Pa, °C |
| GPS → `umsg_sensors_gps_t` | ~10 Hz (RMC and GGA at 5 Hz each) | lat, lon, alt, speed, course | degrees (double), m MSL, m/s, ° true |
| CRSF → `umsg_rc_input_t` | 50 Hz (poll) | channels[16] | µs, 1000..2000 |
| Nav → `umsg_nav_state_t` | 800 Hz | quat, euler, gyro, pos/vel NED, alt | body→NED quaternion, °, °/s, m and m/s NED (down positive), alt in m (up positive) |
| Mission → `umsg_mission_state_t` | ~50 Hz | mode, armed | enum, 0 or 1 |
| Guidance → `umsg_guidance_setpoints_t` | 800 Hz | w[3], vel_b[2], climb_rate | rad/s; m target or 0..1 throttle; m/s up positive |
| Control → mixer | 800 Hz | pid_data[4] | roll, pitch, yaw −1..+1; throttle 0..1 |
| Mixer → DShot | 800 Hz | motorOutputs | 0.05..1.00, then DShot 147..2047 |
| Mixer → PWM | 800 Hz writes, 50 Hz pulse | servoOutputs | µs, 1167..1833 in practice |

---

## 10. Gaps and observations

These came up while tracing the code. They describe what the code does now, not decisions about what it should do.

- **No sensor low-pass filtering yet.** `Imu_Update` and `Mag_Update` both carry a `TODO` and pass the samples through unfiltered. The only filters in the rate path are the 60 Hz PT1 on each PID's D-term measurement and whatever the BMI323 does on-chip.
- **The rate loop uses the raw gyro.** Control reads `rate.gyro`, which is the IMU gyro unchanged until the low-pass stage exists. The gyro bias that Madgwick learns in its 9DOF update corrects the attitude estimate only. The rate PIDs never see it.
- **The 9DOF accel gate disagrees with its comment.** The comment in `MadgwickFilter_Update_6DOF_` says the 9DOF path "drops just the accel rows". In fact `MadgwickFilter_Update_9DOF_` sets `beta = 0` when the accel magnitude is outside 0.9..1.1 g, which also drops the mag correction for that step. The gyro bias still updates through ζ. `common/filter.c:232`.
- **`CLAUDE.md` is out of date on horizontal estimation.** It says `pos_ned[0..1]` and `vel_ned[0..1]` come straight from GPS with no accel aiding. `nav.c` now runs `HorizontalFilter_Predict` and `HorizontalFilter_Correct`, and feeds GPS-derived translational acceleration back into the attitude filter.
- **The pitch lift term does nothing on the active profile.** `Mixer_MixMotors` adds `pitch_i·abs(P)` to collective, but every pitch weight in `g_TiltMotorMix` is 0.
- **The mixer profile is hardcoded.** `Mixer_Init` always selects `TILT_ROTOR`, and the airplane and test profiles are unreachable.
- **No RC failsafe action.** A lost link sets `link_quality` to 0 and logs a warning, but guidance and control keep flying the last stick values.
