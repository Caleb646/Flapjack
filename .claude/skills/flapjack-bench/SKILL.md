---
name: flapjack-bench
description: How to work with the real flapjack-v1 board on the bench - the safety rules for arming and flashing, driving the FC over the debug-UART shell (arm, disarm, set_pid, crash_report), and seeing inside the running CM7 over the ST-Link without halting it (live variable reads, RAM buffer dumps, CPU profiling by halt sampling). Use for any test that powers, flashes, arms or spins motors/servos on hardware, for "the board went quiet / won't arm / motor won't spin / motor shakes", and before writing a bench script. For build/flash command syntax use flapjack-tooling; for SIL-only bugs use flapjack-sil-debugging.
---

# Working with the flapjack-v1 bench

Command syntax lives in **flapjack-tooling**. This skill covers method: what is safe, how to
see inside the running board, and what the symptoms seen so far actually meant.

## Rules that are not negotiable

- **Never arm unless the user asked for that specific arm in the current turn.** An earlier
  approval does not carry over. Before the first spin of a session, confirm that the props are
  off. Debug without arming wherever you can (code, disarmed captures, SWD reads, SIL), and when
  an arm would settle a question, say so and ask.
- **Give a command summary before running anything, and a heads-up before every flash** (the
  user may need to power the board).
- **Every arm script must guarantee the disarm.** Send it on every exit path, after a bounded
  hold (8-15 s). A script that arms and then crashes leaves a live motor behind. `bench arm`
  does this already; use it rather than writing your own.
- **A reset re-runs the IMU's offset calibration, which needs the vehicle completely still.**
  Before a reset (`openocd ... -c "reset run"`, a flash, or a power cycle), ask the user to keep
  it still. Then check the gyro bias (below) before arming. To clear a RAM capture counter, write
  it over SWD (`mww`) instead of resetting.
- **Bench orientation:** only about 25 deg of tilt, never inverted (see the bench-tilt memory).

## The tools: `board.py bench`

Use these before writing any script. `python Scripts/board.py bench --help` has the full syntax.

| Command | What it does |
|---|---|
| `bench log --seconds 10 --grep "HB up"` | Prints decoded log lines (`function: msg`); `--out` also saves the raw stream |
| `bench shell status` | One line from mission (arm blocker or `ready`, attitude, settle time left, the boot gyro check and its offset) and an HB line (CPU idle, the topic rates, motor state, write rates, saturation), from the Heartbeat the command asks for. The first thing to run when the board will not arm |
| `bench shell disarm` / `crash-report` / `set-pid roll kd 1.39e-5` | Sends one shell command and waits for its acknowledgement |
| `bench arm --hold 8` | Checks the gyro bias over SWD and refuses above 0.5 deg/s. Then re-sends the arm every 10 s until `Motors armed` (up to `--wait`, 180 s), holds, and disarms on every exit, Ctrl-C included. Exit 2 means no disarm acknowledgement: check the board at once |
| `bench gyro-bias` | Averages `s_Control.gyro` at rest. Run it after any reset |
| `bench peek SYM[+OFF] --count N --type f32 --samples K` | Reads live words over SWD without halting |
| `bench dump SYM[+OFF] LEN FILE` / `bench poke SYM[+OFF] VALUE` | Saves memory to a file / writes one word (e.g. resets a capture counter) |
| `bench profile --samples 120` | Halt-samples the running task and the hot functions; `IDLE` share is the headroom |
| `bench capture FILE.csv` | Reads the flight capture (below) to CSV: timestamp, gyro, rate setpoint, PID outputs, thrust, motors, servos |
| `bench imu-capture FILE.csv` / `bench arm --imu-capture FILE.csv` | Freezes and reads the 3.2 kHz IMU FIFO ring (below), then restarts it. Prints the measured rate, clipped frames and FIFO overflows. With `arm`, the freeze comes just before the disarm, so the ring ends on armed data |

The SWD commands resolve symbols against the ELF that `board.py flash` last wrote
(`Build/<board>/flashed.json`). Pass `--elf` if the board was flashed some other way, for
example from a worktree. `gyro-bias` stops with an error if `s_Control.gyro`'s timestamp isn't
advancing, which is also what a wrong ELF looks like.

The boot log names the running image as `Firmware <hash>[-dirty] <Debug|Release>`. Check it
against the ELF you are reading symbols from.

## The hardware

| What | Where |
|---|---|
| Debug UART | COM4, CP210x, 460800 8N1. Every byte is a frame: log lines are `Log` records (id 7), so a plain terminal shows nothing readable; use `bench log`. The shell rides the same wire |
| ST-Link | STLINK-V3 (its VCP is COM3, unused). OpenOCD with `Scripts/stm32h747_dual_core.cfg` |
| Motors | DShot bit-banged on PH6 (M1, the left ESC) and PH9 (M2): TIM6 paces DMA into GPIOH BSRR. Buffer `g_DShotBB` in SRAM4 (0x38000000) |
| Servos | PA3 (TIM5 CH4, connector LS4, servo 1) and PC6 (TIM8 CH1, connector RS1, servo 2). The other servo connectors are undriven. The right side's headers mirror the left's: GND is on the outer column on both sides |
| RC | CRSF on USART3. The GUI's stick panel only reaches the SIL bridge, never the board |

"Access is denied" on COM4 means something else has the port open, usually `board.py gui`.
Don't kill it; ask the user to disconnect. OpenOCD and COM4 can be used at the same time.

## Talking to the FC: the shell

`bench shell` and `bench arm` cover the commands. For a custom script: frames are
`link.framing.frame(6, Command.SerializeToString())`, with `Command` from
`proto.flapjack_pb2`. Run from the repo root with `Scripts` on `sys.path` and the venv Python:

```python
import sys; sys.path.insert(0, 'Scripts')
from proto import flapjack_pb2
from link.framing import frame
def arm_frame(arm):
    c = flapjack_pb2.Command(); c.arm_disarm.arm = arm
    return frame(6, c.SerializeToString())
def set_pid_frame(axis, gain, value):   # flapjack_pb2.ROLL/PITCH/YAW, KP/KI/KD/INTEGRAL_LIMIT
    c = flapjack_pb2.Command(); c.set_pid.axis = axis; c.set_pid.gain = gain; c.set_pid.value = value
    return frame(6, c.SerializeToString())
```

- **Arming is a one-shot request, and the gate usually refuses it at first.** `mission.c` wants
  roll, pitch and yaw all within 1 deg for 3 s. Heading converges slowly, so expect about
  45-60 s after boot. Every refused shell request logs `arm blocked - <reason>` (the RC
  switch's standing request logs only when the reason changes). Re-send the arm every 10 s
  until `Motors armed` appears, then hold, then disarm.
- **The boot gyro check.** Once the vehicle has been still for 2 s after boot, mission logs
  `gyro rest offset X Y Z mdeg/s`. Past 500 mdeg/s on any axis it logs a warning and blocks
  arming with `gyro calibration bad` until a reset, because the BMI323 calibrated while the
  vehicle moved. Until the vehicle is still the blocker reads `gyro check waiting for the
  vehicle to be still`.
- **`set_pid` changes live gains in RAM only.** A reset brings back the `cfg.h` values. Each one
  is acknowledged as `Shell: set pid axis=A gain=G value=V e-6`.
- **`crash_report`** re-logs the crash record held since power-on.

**Zeroing roll/pitch/yaw P, I and D is the open-loop test.** It holds both motors at a constant
idle (`CFG_MIXER_IDLE_THROTTLE`) with no feedback. A motor that is smooth there and shakes
closed-loop is a control problem, not an ESC or motor one. Raising one gain back at a time
isolates the term.

## Seeing inside the running board over SWD

`bench peek/dump/poke/profile/gyro-bias` wrap what follows. Use raw OpenOCD only for what
they don't cover. Attaching does not halt or reset the CM7, and `read_memory` works on a
running target:

```
openocd -f Scripts/stm32h747_dual_core.cfg -c init -c "targets stm32h7x.cpu0" \
        -c 'echo "V [read_memory 0xADDR 32 N]"' -c exit
```

- **Symbol addresses:** `Tools/msys/mingw64/bin/arm-none-eabi-nm.exe -S <elf> | grep -w sym`.
  Statics show up too (`b`/`d`). Use the ELF that was **actually flashed** (Debug and Release
  differ), and redo the lookup after every rebuild.
- **Struct layouts:** both builds carry `-g`, so `arm-none-eabi-gdb <elf>` with `ptype` or
  `print &s_X.field` gives exact offsets. Without gdb, find fields by their shape: a unit
  quaternion is 4 floats with norm 1, timestamps grow by about 1250 per 800 Hz sample.
- **Bulk reads:** `dump_image <C:/path/file.bin> 0xADDR 0xLEN`. OpenOCD is a native Windows
  program, so give it `C:/...` paths, not `/c/...`. It moves about 120 KiB/s.
- **Torn reads:** a buffer the CPU rewrites at 800 Hz (the DShot buffer, the mixer outputs) can
  change in the middle of a read. Words the code cannot produce, or bit timings that fit no
  frame, mean a torn read. Halt briefly (`halt`, read, `resume`) when it has to be exact.
- **Writes:** `mww 0xADDR value` writes to a running target. Use it to reset a capture counter
  without a reboot.
- `hla does not support multicore debugging` is a harmless warning. Only cpu0 (the CM7) matters,
  since the CM4 runs no tasks.

### Useful reads

- **Gyro bias, before any arm:** average about 20 reads of `s_Control.gyro.xyz_dps`
  (`Control_t` in `tasks/control/control.c`; the gyro follows 4 handles and `usLastUpdateTime`).
  At rest it should be within about 0.1 deg/s. One case read **-3.7 deg/s** on z after a reset
  while the vehicle was being moved. The estimate then drifted 3.7 deg/s and the arm gate (rightly)
  never opened.
- **Attitude and settle state:** `s_Mission` (`lastNav.quat`, `settleEuler`, `usSettleSince`).
- **What the ESC receives:** decode `g_DShotBB.buffer`. There are 144 words, 8 samples per
  bit; a sample's set bit is `pin`, its reset bit is `pin << 16`; 6 of 8 high = 1, 3 of 8
  high = 0. Then check the DShot checksum per pin.

### CPU profiling by halt sampling

When the board goes quiet without crashing, sample which task is running. Repeat about 120
times: `halt`, read the task name from `pxCurrentTCB` (name at offset 0x34), `resume`,
`sleep 23`. The share of `IDLE` is the headroom. Resolve `pc` with
`arm-none-eabi-addr2line -f -s -e <elf>` to see which function is hot.

### High-rate capture (more than the UART can carry)

The UART can't carry 800 Hz data. For the rate loop, set `CFG_FLIGHT_CAPTURE_SAMPLES` in
`cfg.h` (6400 = 8 s, 358 KB) and rebuild. `g_FlightCapture` then fills from each arm, one
sample per rate-loop step, until full, and keeps its contents after the disarm until the next
arm. Read it with `bench capture FILE.csv` and analyse it with numpy. It is 0 (compiled out)
in what gets committed.

For vibration above 400 Hz, set `CFG_IMU_FIFO_CAPTURE_SAMPLES` (12800 = 4 s, 150 KB). The
BMI323 always runs accel and gyro at 3.2 kHz into its FIFO, and Imu_Task drains batches of 4 on
the watermark interrupt (800 Hz). The flag adds `g_ImuCapture`, a ring holding every raw frame
that always records until `bench` freezes it. The frames are raw
counts in the die frame, with the part's own accel sign; the CSV scales them to m/s2 and deg/s.
The boot log says `IMU FIFO capture build` so the image is not mistaken for a normal one. Both
captures at once need `CFG_FLIGHT_CAPTURE_SAMPLES` at 4096 or less to fit in RAM_D1. The ranges
are ±8 g and ±1000 deg/s; the capture reports clipping against whatever the build set.

For anything else, add a **temporary** static buffer in the loop of interest, filled while
armed (back the file up to `Build/` first and mark it `TEMPORARY DIAGNOSTIC - remove`), and
`bench dump` it. Restore the file and rebuild before anything is committed, then check the
symbol is gone from the ELF.

## Build choice

**Debug is fine for armed work** (on main since 3426bc0, 2026-12-07). The CM7 runs at 400 MHz
from PLL1 with the I-cache on, and Debug builds at `-Og`. Disarmed it idles at 89%. At `-O0`
it idled at 83% disarmed and 76% armed (props off, 240 samples), and the disarm landed at once.

Before that, the Debug build (`-O0`, 64 MHz HSI, no caches) was about 20% idle disarmed and
saturated the CPU when armed (first row below). If an armed board goes quiet again,
halt-sample before suspecting anything else. Halting distorts the heartbeat while you sample:
rates drop to 540-730 Hz and GPS can report a lost fix. Read the heartbeat before or after
sampling, never during.

Release (`-f r` on both build and flash) is still the image to use when its timing has to
match the SIL, which flies Release.

## What symptoms have meant

| Symptom | What it was |
|---|---|
| Log stops mid-line on arm, no heartbeats, disarm ignored, empty crash report | CPU starvation (the 64 MHz `-O0` Debug build, before a5775f4). Nothing faulted, so nothing was recorded. Halt-sample to confirm |
| ESC plays its arm tone, motor never spins | The arm frame is all zeros and survives anything. Throttle frames were corrupt (both motors' packets OR'd onto every pin, fixed in 5377767). Decode the live buffer |
| Motor shakes violently once armed, smooth open-loop | Rate-loop D term exciting a ~47 Hz structural mode of the bench setup. Roll/pitch D halved in 3154443 |
| `arm blocked - attitude estimate still settling` for minutes | Bad boot gyro offset (vehicle moved during calibration) or the vehicle being handled. Check the bias. Firmware with the boot gyro check reports a bad offset as `gyro calibration bad` instead |
| `GPS fix lost` repeating | Usually the vehicle or antenna being moved |

The SIL never exercises DShot, CPU time, structural modes or real sensor calibration, so a
clean SIL run says nothing about any of these. Bench-check them.
