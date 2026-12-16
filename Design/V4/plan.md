# Flapjack V4: merged MCU and sensor board plan

**Status: board routed, 2026-12-15.** The schematic and layout are in [`fc_brd/`](fc_brd/); see [schematic](#schematic) and [layout](#layout). Not yet ordered.

V4 merges the V3 MCU board and V3 sensor board into one 4-layer board that JLCPCB assembles on
one side. The V3 power board is reused unchanged. The goal is the lowest JLCPCB order that keeps
the STM32H743 and its firmware: no port to another MCU, and no FPGA.

Unless this plan says otherwise, every V3 decision in [`../V3/pinmap.md`](../V3/pinmap.md) still applies:
port pins, bootloader pull-ups, USB pair geometry, power mux, and external connectors.

## What changes from V3

| Area | V3 | V4 | Why |
|---|---|---|---|
| Boards | MCU board + sensor board, joined by MB1/MB2 | One board | Removes the Samtec MB1/MB2 set ($156.60 per 5 sets), one PCB, and one assembly order |
| Magnetometer | MMC5983MA on SPI4 | **IST8310 on I2C2** | MMC5983MA had 0 stock at JLCPCB (pre-order only). IST8310 is C2683055, about $2.35, 5,396 in stock |
| Debug probe | RP2040 probe on the sensor board | STDC14 debug connector (J5) for the bench STLINK-V3SET: SWD, `NRST`, `SWO`, and its virtual COM port on `USART1` | Removes the RP2040, its flash, crystal, gate drivers and BOOTSEL: about 12 part types |
| USB-C data | To the RP2040, 0 Ω option to the STM32 | Straight to STM32 OTG FS (`PA11`/`PA12`) | Flashing and log download with no probe and nobody at the board; see [unattended flashing](#unattended-flashing-and-log-download) |
| Log flash | W25N01GV 1 Gbit SPI NAND, WSON-8 | W25Q128JVSIQ 128 Mbit NOR, SOIC-8 (C97521, Basic, $2.08, 88,992 in stock) | $6.80 less per board and no X-ray. Holds about 7 minutes of logs at the estimated 40 kB/s, enough for hover tests |
| 3.3 V inductor | Coilcraft XGL4020-222MEC, $4.98 | Sunlord WPN4020H2R2MT (C98361), $0.08 | About $4.90 per board |
| Spare signals | 33 spares through MB1/MB2 | Only J3 TELEM (USART6) is broken out, plus `SERVO5` to `SERVO8` on PB1 | No connector to carry them; unused MCU pins stay unconnected |
| MCU-to-sensor height | MCU board hangs under the sensor board | Gone | Power-board parts get the full 11.81 mm under the board, with no 3.55 mm zone |

Kept: STM32H743IIT6 (LQFP-176, C89597), BMI323, BMP581, TPS62912 buck, TPS2116 power mux with
T521V hold-up, TPS2553 external port switch, USBLC6 ESD, BOOT0 and RESET buttons, J1 GPS, J2 RC,
J3 TELEM, and PB1 to the power board.

**MCU package.** Stay on LQFP-176 so the V3 pin map and firmware pins carry over unchanged. The
same die in TFBGA-100 (`STM32H743VIH6`, C964146, $8.13) saves about $2 per board. But it needs a
new pin map, BGA fan-out and X-ray, so it is not worth it at this volume.

## Board

- **Outline:** 70 × 70 mm, 4-layer, 1.6 mm, ENIG. 70 × 70 is JLCPCB's Standard PCBA minimum, but
  JLCPCB still requires edge rails and fiducials for assembly. Order "Edge Rails/Fiducials: Added by
  JLCPCB", with the assembly remark asking for rails on the top and bottom edges only, attached with
  mouse bites (`production_review.md` items 19 and 27). The rail fee for 4-layer was not shown before
  upload.
- **Stackup:** JLC04161H-7628 (free). The 90 Ω USB pair geometry in the V3 pin map depends on it.
- **Mechanics, fixed by the V3 power board:**
  - M3 holes and PB1 stay where they are on the V3 sensor board ([`placement.md`](../V3/sensor_brd/placement.md)):
    H1 to H4 at (−3.2, −3.2), (57.2, −3.2), (−3.2, 57.2) and (57.2, 57.2) in V3 MCU coordinates, 12 mm standoffs (brass or nylon, with non-ferrous screws: H1 is 11.7 mm from the IST8310), PB1 `SFM-115-02-L-D-A` centred at (27.0, 58.0)
    with pin 1 at the right end and the odd row toward the board centre.
  - The 3 mm of extra outline can go on any side, as long as it contains H1 to H4 and PB1.
  - The M2 holes H5 and H6 are dropped: they only held the MCU board.
- **Sides:** all JLCPCB-placed parts on the top. PB1 is the only underside part, and it is hand-soldered.
- **Assembly:** Standard PCBA. JLCPCB lists BMI323, BMP581 and IST8310-class LGA sensors as "Standard
  only", so Economic PCBA is not possible with on-board sensors.

## Placement rules

- **IST8310:** in the corner farthest from the 3.3 V buck inductor, PB1 (servo and ESC current), and
  USB-C. In V3 that is the top-left corner (x < 20, y < 15), which the power board already keeps clear
  of current loops. No copper pour, ferrite or current loop under it.
- **BMI323:** at the stack centre (26, 27), as in V3, on solid ground.
- **STM32H743:** central, with the buck and crystal beside it. The buck and its switching loop go in
  the corner diagonally opposite the IST8310.
- **W25Q128JV:** beside SPI2 pins 131 to 134, as in V3.
- **Edge parts:** J1 to J4, buttons and LEDs on the same edges as in V3 placement, so cables and
  the airframe still fit. J4 USB-C must be reachable with the board installed, because it is the
  flashing and log port. Put J5 on an edge that the STLINK-V3SET flat cable can reach.

## Pin changes from V3

Only the magnetometer, the debug path, the servo outputs and the external 5 V fault flag change. Every other active pin is as in the V3 pin map.

| Net | MCU pin | V3 | V4 |
|---|---|---|---|
| `BATT_SDA` / `BATT_SCL` | `PF0` / `PF1` | I2C2 to INA226 on the power board | I2C2 shared by the INA226 (0x40) and the IST8310 (0x0C, `CAD0` and `CAD1` strapped to GND). The 2.2 kΩ pull-ups stay |
| `MAG_INT` | `PF3` | MMC5983 interrupt | IST8310 `DRDY` (EXTI3) |
| `MAG_CS` → `MAG_RST` | `PF4` | MMC5983 chip select, 10 kΩ pull-up | IST8310 reset, with a pull-up so it stays out of reset while `PF4` floats |
| `MAG_SCK` / `MAG_MISO` / `MAG_MOSI` | `PE2` / `PE5` / `PE6` | SPI4 | Unused |
| `DBG_TX` / `DBG_RX` | `PB14` / `PB15` | USART1 to the RP2040 probe | USART1 to J5 virtual COM port pins (see [debug connector](#debug-connector-j5)). Keep the `PB15` 10 kΩ pull-up |
| `SWDIO`, `SWCLK`, `SWO`, `NRST` | `PA13`, `PA14`, `PB3`, `NRST` | RP2040 probe | J5 |
| `USB_DP` / `USB_DM` | `PA12` / `PA11` | 0 Ω option from USB-C | USB-C through the USBLC6 and fitted 0 Ω links R115/R116. There is no second route |
| `PWM_SP1` → `SERVO5` | `PA2` (TIM5_CH3) | Spare PWM, PB1 pin 16 | Servo output on the same pin |
| `PWM_SP2` → `SERVO6` | `PA3` (TIM5_CH4) | Spare PWM, PB1 pin 18 | Servo output on the same pin. The 10 kΩ pull-up stays for the bootloader |
| `SERVO7` / `SERVO8` | `PB0` / `PB1` (TIM3_CH3 / TIM3_CH4, AF2) | Spare | PB1 pins 22 / 24 through 680 Ω R141 / R142 |
| `EXT_FAULT` | `PH15` (EXTI15) | Unused | U108 TPS2553 `/FAULT`, open drain, active low, with a 10 kΩ pull-up R143 to +3V3. Goes low while the +5V_EXT current limit or thermal shutdown is active |

**Servo outputs.** The FC board drives eight servo signals, so more servos only need a new power
board. The V3 power board brings out S1 to S4; `SERVO5` and `SERVO6` end at its test pads TP1 and TP2
(the power board's, not this board's TP1/TP2), and PB1 pins 22 and 24 are GND on it. R141 and R142 limit a driven `SERVO7` or `SERVO8` to 5 mA into
that GND. A power board for eight servos needs headers for `SERVO5` to `SERVO8`, pins 22 and 24 off
GND, and servo rail current for eight servos (V3 has two 3 A rails of two servos each).

## Parts and cost

Prices are JLCPCB live prices from 2026-12-14. Recheck stock on every Extended line on the day of ordering.

| Part | Role | LCSC | Price | Stock |
|---|---|---|---:|---:|
| STM32H743IIT6 | MCU | C89597 | $10.07 | 1,242 |
| BMI323 | IMU | C5368700 | $3.23 | 3,685 |
| BMP581 | Barometer | C5362283 | $2.20 | 18,409 |
| IST8310 | Magnetometer | C2683055 | $2.35 | 5,396 |
| W25Q128JVSIQ | Log flash | C97521 | $2.08 | 88,992 |
| TPS62912RPUR | 3.3 V buck | C3198056 | $1.90 | 13,640 |
| TPS2116, TPS2553, USBLC6 | Power mux, port switch, USB ESD | as V3 | $1.07 total | in stock |
| T521V107M016ATE050 | 5 V hold-up | C212713 | $1.29 | in stock |
| FTSH-107-01-L-DV-K | J5 STDC14 debug connector | C5307809 | $3.68 | 1,774 |
| USB4105-GF-A-120 | USB-C receptacle | C5184243 | $1.06 | 6,448 |
| WPN4020H2R2MT (Sunlord) | 3.3 V buck inductor | C98361 | $0.08 | 21,722 |

Estimated parts cost is about $33 per board. The final BOM is 44 part types (18 Basic, 5 Preferred
Extended, 21 Extended; `production_review.md` item 24) and 5 leadless parts per board that need X-ray:
BMI323, BMP581, IST8310, TPS62912 and Y1.

| Cost, Standard PCBA | **2 of 5 PCBs assembled (chosen)** | All 5 assembled, for comparison |
|---|---:|---:|
| PCB, 70 × 70 mm 4-layer ENIG | $25 | $25 |
| Assembly: setup, stencil, fixture and handling ($65), 37 part types ($57), X-ray, joints | $140 | $147 |
| Parts, including minimum-order overhead | $72 | $169 |
| Shipping | ~$20 | ~$25 |
| **Total** | **~$257** | **~$366** |

**Quoted with the real files (2026-12-14):** $270 at JLCPCB and $273 at NextPCB for the chosen 2 of 5,
before any rail fee. These supersede the estimate in the table, which assumed 37 part types.

The table totals superseded the ~$207 and ~$284 given in chat on 2026-12-14. Those left out the $14.93
Standard handling fee and assumed fewer part types. JLCPCB coupons usually take $15 to $20 off.

The order is 5 bare PCBs with 2 assembled. The other 3 stay bare for later assembly or rework, and
assembling them later pays the fixed assembly fees again.

**Cost levers, in order of size:**
1. Fewer part types, at $1.53 each: merge resistor values (LED resistors to one value), use one LED
   color, and drop parts whose only job was the RP2040 probe.
2. Recheck the part count after the schematic: each removed type saves $1.53.

**Not included:** the V3 power board, and user-supplied parts per set: the `SFM-115-02-L-D-A` PB1
socket ($4.96) and three JST-GH headers.

## Schematic

The KiCad project is [`fc_brd/fc_brd.kicad_pro`](fc_brd/fc_brd.kicad_pro). It was built from copies of
the V3 sheets; all sheets connect through global labels, as in V3.

- **Sheets:** MCU Ports A-D, MCU Ports E-I, MCU System, MCU Power, 3V3 Buck (from the V3 MCU board);
  Sensors, USB Power, IO (from the V3 sensor board); Stack and Debug (new: PB1, J5, H1 to H4).
- **References:** MCU-board parts keep their V3 references. Sensor-board parts are their V3 reference
  plus 100 (V3 sensor `U1` is V4 `U101`), except D1 to D6, J1 to J4, SW2 and SW3, which did not clash.
- **Removed:** MB1/MB2 and the RP2040 probe. Unused MCU pins carry no-connect flags.
- **Added:** R141 and R142 (680 Ω, C25130) in series with `SERVO7` and `SERVO8` at PB1, on the
  Stack and Debug sheet.
- **R140:** the TPS2553 RILIM is 24 kΩ (C25769), not V3's 43.2 kΩ. This raises the `+5V_EXT` limit to 989 to 1170 mA for the
  J3 WiFi bridge; see [power budget](#wireless-telemetry-j3).
- **Changed:** U3 is the W25Q128JVSIQ; U103 is the IST8310 with 100 nF on AVDD (C105) and DVDD (C106)
  and 4.7 µF on C1 (C107); R104 is the `MAG_RST` pull-up; L1 is the WPN4020H on
  `Inductor_SMD:L_Sunlord_SWPA4020S` (the XGL4020 footprint's pads sit inside the WPN terminals).
- **ERC:** clean (no errors or warnings). The leftover no-connect flags and V3 notes were deleted in
  eeschema, and every sheet title reads "Flapjack V4 FC board".
- **No LCSC number:** PB1 is hand-soldered, as in V3. J1 to J3 are JLCPCB-placed since 2026-12-16
  (C133065, C189895).

## Layout

Board coordinates are V3 MCU-board coordinates (KiCad minus 100), as in the V3
[`placement.md`](../V3/sensor_brd/placement.md).

- **Outline:** x −9.5 … 60.5, y −6.5 … 63.5, 2 mm corners. The top and right edges are the V3 sensor
  board's, so J1 to J4 sit exactly where they did. The extra width is on the left (SW2, SW3, D1 to D3
  moved 3 mm left with it) and the extra height at the bottom (D4 to D6 moved 2 mm down).
- **Layers:** F.Cu, In1.Cu, In2.Cu, B.Cu. KiCad has no stackup section; JLC04161H-7628 is picked on the
  order form.
- **Rules:** V3 MCU-board rules and net classes (Default 0.1 mm clearance, 0.15 mm track,
  0.45/0.2 mm via; Power, BuckPower, USB classes by net pattern). An MCP save resets the rules
  in `.kicad_pro`, so re-apply them after the last MCP save.
- **PB1:** pad for pad identical to the V3 sensor board (checked numerically).
- **STM32 group:** U1, its decoupling, Y1, U3 and FB2 at their V3 MCU-board positions.
- **Buck:** the V3 buck group moved 19 mm right, to the bottom-right corner, diagonally opposite U103.
- **Sensors:** U103 (IST8310) at (6, 4) in the top-left corner. U102 (BMP581) at (4, 26) beside the
  STM32's baro SPI pins. U101 (BMI323) at (21, 45), just below the STM32's IMU SPI pins (51 to 55):
  the plan's stack-centre spot (26, 27) is under the STM32 now that both are on one side.
- **Power and USB:** the TPS2116 mux and C128 over PB1's +5V_PWR end; USBLC6 and the CC and VBUS
  divider resistors beside J4; the TPS2553 between J3 and the flash. U105 (USBLC6) sits at (49, 31.5)
  rotated 270° so D+ and D− pass straight through its pin columns, with R115/R116 upright above it
  at (49.95, 28) and (48.05, 28) and C108 at (51.6, 34.2).
- **J5:** on the top edge at (48.85, −1.8), between J1 and H2.
- **R141, R142:** on the top side directly above PB1 pins 22 and 24, at (23.19, 53.5) and
  (21.92, 53.5), below the STM32's `PB0`/`PB1` pins.
- **Routing:**
  - In1.Cu is a solid GND plane and In2.Cu a solid +3V3 plane.
  - Signals are on F.Cu and B.Cu only.
  - Routes copied unchanged from the V3 MCU board: around the STM32 (HSE, VCAP, VDDA, decoupling and bootloader straps) and the buck (moved with it).
  - The USB pair is routed by hand: D− crosses under D+ on B.Cu between J4's two pin rows.
  - Freerouting did the rest.
  - The +5V feeds to the buck input are 0.4 mm on B.Cu.
  - F.Cu and B.Cu carry GND pours, cut back from the top-left corner (x < 8, y < 6) so no outer copper sits under U103. The inner planes do run under it; they carry no switching loop.
  - GND pads that got only one thermal spoke have a short stub to the pour or a GND via. Y1 pad 2 and PB1 pad 2 have no room for one and use a solid zone connection instead.
- **Pick and place:** U103, J1 to J3 and J5 are SMD on the board; PB1 is excluded from the
  position file (hand-soldered).

## Firmware changes

These replace the V3 list where they differ. No `flapjack_v3` target exists yet, so write one board
target for V4 and do not build V3 first.

- **Magnetometer:** add an IST8310 driver on I2C2 beside `Firmware/drivers/mag/mmc5983.c`, selected
  through the driver profile. It shares I2C2 with the INA226 driver, so both need one bus owner or a lock.
  From datasheet v1.2: `WHO_AM_I` (0x00) reads 0x10; only single-measurement mode exists (write
  0x01 to `CNTL1` 0x0A per sample, up to 200 Hz); `DRDY` is active high by default and clears when the
  data is read; wait 50 ms after power-up before the first access.
- **Flash:** the driver becomes a W25Q128JV NOR driver on SPI2 (`PI0` to `PI3`): 3-byte addressing,
  256-byte page program, 4 KB / 64 KB erase, and no bad-block handling. `Firmware/drivers/st/flash/`
  is written against the W25N01GW NAND header and needs rewriting.
- **Debug UART:** unchanged on USART1, now reached through J5. 3 Mbaud for log download is an exact STLINK-V3SET rate
  (192 MHz / 64), inside its 16 Mbps VCP limit. ST warns of data loss above 12 MHz on a heavily
  loaded line, which 3 Mbaud is well below.
- **USB, boot stage and watchdog:** required; see [unattended flashing](#unattended-flashing-and-log-download).
- **Servos:** `SERVO5` and `SERVO6` on TIM5_CH3/CH4, `SERVO7` and `SERVO8` on TIM3_CH3/CH4. Leave
  all four off with the V3 power board, which has no headers for them.
- Everything else in the V3 list still applies: single-core H743 target, `PD8`/`PD9` receiver,
  BMP581 driver, INA226 driver, status LEDs, `USB33DEN`, 400 MHz clock tree.
- **V4 target checklist** (from `production_review.md` items 46–65):
  - Build: `STM32H743xx` in `mcu.cmake` with H743 startup and system files; replace the C1/C2 reset
    flags; guard the first `RCC_FLAG_D2CKRDY` wait in `platform.c` (lines 37–41), which may hang on single-core
    silicon.
  - Clocks: 25 MHz HSE /5 ×160 /2 = 400 MHz; 48 MHz for USB (HSI48 + CRS, or PLL3Q); USART1 and USART6
    kernel clocks that make 3 Mbaud exact. 100 MHz is +1 % off.
  - Linker: app at 0x08020000 behind the boot stage, not 0x08000000 with 1 MB.
  - Debug: the WFI idle hook drops SWD unless `DBGMCU` keeps debug alive in sleep.
  - Write the target fresh, not as a copy of `flapjack_v1`. The MMC5983 driver drives `PF4`, which
    holds the IST8310 in reset, and the old RC (`PB10`/`PB11`) and flash (SPI3) pins are wrong. Select
    IST8310 and BMP581 in `drivers/profiles/default.cmake`.
  - I2C driver with a per-bus lock (IST8310 and INA226 share I2C2). The IST8310 needs a single-measurement
    trigger, because the mag task waits on `PF3`.
  - Servo driver: lift the 2-servo limit in `target.h` and the timer-handle array in `pwm.c`. Servos share
    frame rates per timer: S1, S3, S5 and S6 on TIM5; S2 and S4 on TIM8; S7 and S8 on TIM3. `pwm.c`
    fixes every timer at 20 ms, so per-group rates need new code.
  - DShot stays bit-banged: TIM12 (`PH6`/`PH9`) has no DMA request, so timer-DMA DShot can't run on
    these pins.
  - UART: add USART6 with RTS/CTS and DMA receive. The debug USART1 also needs DMA receive at 3 Mbaud.
  - `EXT_FAULT` (`PH15`): no internal pull (R143 is the pull-up). It is a level, low for as long as
    +5V_EXT is overloaded, so trigger on both edges or poll it. The TPS2553 holds it off for about
    7.5 ms, so brief current-limit spikes never show. Report it as a +5V_EXT (GPS and receiver)
    overload.
  - The ROM bootloader's Go command requires the image's initial stack pointer to be below RAM end
    − 16 bytes (AN2606, every H74x version). `cm7_flash.ld` puts `_estack` exactly at the end of
    RAM_D1, so lower it before starting any image through USB DFU.
  - USB: PCD HAL, `USB33DEN`, CDC class; turn off hardware VBUS sensing and read `PA9` as a GPIO, because
    the divider's 3.0 V may sit below OTG's session-valid threshold.
  - Drivers still to write: W25Q128 NOR, BMP581, INA226, status LEDs, boot stage, watchdog.
  - Set unused MCU pins (about 80) to analog mode.
  - Under USB-only power, don't drive the PB1 servo and motor pins high until the INA226 reads a bus
    voltage above 5.5 V (after its conversion-ready flag), and re-check it continuously. The INA226 runs
    from the FC's +3V3, so it answers on USB alone. The power board's 270 Ω series resistors limit
    back-feed on S1–S4 and MOTOR1/2 to about 10 mA; S7 and S8 have the FC's 680 Ω. Today `DShotBB_Init`,
    the ESC configuration pass in `main.c` and servo PWM start all drive these pins at init, so they
    move behind that check, and the ESC settings pass runs once the battery appears.
  - INA226 (power board, [`power_review.md`](power_review.md) P3): address 0x40; write CONFIG (e.g.
    0x4327) and CALIBRATION 0x0800 on every power-up, because it loses them with +3V3. That gives a
    5 mA current LSB (±164 A full scale) with the 0.5 mΩ shunt; bus LSB is 1.25 mV. Current is signed.
    `BATT_ALERT` is PF2, open-drain with the FC's R110 10 kΩ pull-up, so no internal pull; use APOL = 0
    and the bus-under-voltage alert (BUL, MASK bit 12) with limit 0x1130 (5.5 V). Add a bench trim
    factor for the shunt.
  - The power board's MOTOR1/2 pulldowns are 220 kΩ, so the STM32's 30–50 kΩ internal pull-up still
    idles the line high for the BLHeli_S boot settings write (`blheli_boot.c`).
  - Re-measure `IMU_ALIGN` and `MAG_ALIGN` on the first board.

## Decisions

**Decided 2026-12-14:**
- **Log flash:** W25Q128JV NOR (16 MB). The W25N01GV NAND is dropped.
- **Assembly:** order 5 PCBs and have JLCPCB assemble 2.
- **USB-C:** GCT `USB4105-GF-A-120` (C5184243). It is the V3 USB4105 with 1.20 mm shell pegs, the
  longest of GCT's 0.60, 0.95 and 1.20 mm options and the best fit for a 1.6 mm board. Pads and
  holes are unchanged, so the V3 symbol and the
  `USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal` footprint carry over. Confirm the peg
  length in GCT's drawing before ordering. USB4105-GF-A itself had 8 in stock, below its minimum order.
- **Debug connector:** J5, STDC14 for the bench STLINK-V3SET. See below.
- **Flashing:** Claude flashes over USB-C with no one at the board, through a protected firmware boot
  stage. The RP2040 probe is not brought back. See below.

**Decided 2026-12-15:**
- **Servo outputs:** 8 servo outputs on this board, 4 reachable through the V3 power board. See [pin changes](#pin-changes-from-v3).
- **Wireless telemetry:** an external ESP32-C3 WiFi bridge on J3 TELEM, not a module on the board. Flashing stays on USB-C. See [wireless telemetry](#wireless-telemetry-j3).

## Debug connector (J5)

J5 is ST's STDC14: a 2×7, 1.27 mm keyed header that the STLINK-V3SET's supplied 14-pin flat cable
plugs into. One cable carries SWD, `SWO`, `NRST` and the virtual COM port. Pinout from UM2448 Table 6:

| Pin | STLINK-V3SET signal | Connect to | Notes |
|---:|---|---|---|
| 1, 2 | Reserved | Nothing | UM2448: do not connect to the target |
| 3 | `T_VCC` | `+3V3` | Input to the STLINK: it senses the target voltage and does not power the board |
| 4 | `T_SWDIO` | `PA13` | |
| 5, 7 | `GND` | `GND` | |
| 6 | `T_SWCLK` | `PA14` | |
| 8 | `T_SWO` | `PB3` | |
| 9, 10 | `T_JRCLK`, `T_JTDI` | Nothing | Not needed for SWD |
| 11 | `GNDDetect` | `GND` | Driven low by the STLINK; the target may use it to detect the tool |
| 12 | `T_NRST` | `NRST` | |
| 13 | `T_VCP_RX` | `PB15` (`DBG_RX`, USART1 RX) | STLINK output, so it drives the target's RX |
| 14 | `T_VCP_TX` | `PB14` (`DBG_TX`, USART1 TX) | STLINK input, from the target's TX |

- **Part:** Samtec `FTSH-107-01-L-DV-K` (C5307809, $3.68, 1,774 in stock), SMD and JLCPCB-placed.
  ST fits `FTSH-107-01-L-DV-K-A`; the `-A` only adds alignment pegs, which this board does not need.
- **Placement:** on a board edge with the cable side clear. Check its 3D model for the key
  direction so the cable exits away from the board.
- **Role:** J5 is for bench debugging and for flashing the boot stage. Routine flashing and log
  download go over USB-C, so nothing needs J5 during flight tests.

## Unattended flashing and log download

Claude must be able to flash the board and read its logs over USB-C with nobody pressing buttons or
attaching the STLINK. The hardware above already allows this. The rest is firmware and `board.py`.

The plain ROM DFU flow is not enough on its own. Entering it needs either the BOOT0 and RESET buttons
or a command to the running firmware. After a bad image, nothing answers the command.

### Boot stage

A small separate program in the first 128 KB flash sector (`0x08000000`) runs on every reset. The
application is linked at `0x08020000`, and USB flashing only ever writes from there, so no app image
can overwrite the boot stage.
Write-protect that sector in the option bytes as well, so a wrong DFU erase or write fails instead
of removing it.

On each reset it reads the reset cause, a crash counter, and a request flag. The flag and counter live
in RAM that startup code does not clear, or in an RTC backup register. It then jumps to ST's ROM
bootloader (system memory address from AN2606) if **USB VBUS is present** (`PA9`) **and** any of these is true:

- **Requested:** the app set the request flag and reset itself.
- **Crash loop:** the app has reset 3 times in a row without staying up for 5 seconds. The app clears
  the counter once it has run that long.
- **Bad image:** the app's CRC, which the build appends to the image, does not match.

Otherwise it sets the vector table to the app and jumps there.

- **VBUS gate:** no USB cable means never enter the bootloader, so a crash or watchdog reset in flight
  always restarts the app. On this board VBUS exists only when USB is plugged in, because the
  TPS2116 mux output is the separate `+5V` net.
- **Minimal and rarely changed:** clocks stay at reset defaults and there is no USB stack or HAL beyond
  the GPIO read. It is flashed only through J5 with the existing OpenOCD path, never over USB. A
  broken boot stage is the one failure that needs the STLINK.
- **Jumping to the ROM bootloader right after reset** leaves clocks, interrupts and caches at their
  reset state, which the bootloader expects. That is why the app requests DFU by resetting, not by
  jumping directly.

### Application

- **USB CDC serial port** on OTG FS, carrying the same shell as the debug UART. TinyUSB or ST's USB
  device library both support the STM32H743.
- **`dfu` shell command:** refuses while armed; otherwise sets the request flag and resets.
- **Log download command** over USB CDC, reading the W25Q128JV.
- **Independent watchdog (IWDG)** started early in the app, so a hang becomes a reset and counts
  toward the crash loop. Keep the IWDG in software mode (option bytes), so it does not run in the boot
  stage or the ROM bootloader.
- **USB self-check:** if VBUS is present but USB CDC has not enumerated within 5 seconds, the app resets.
  An app whose USB is broken then reaches the bootloader through the crash-loop path, instead of
  running on with no way to send it the `dfu` command.
- **Link and SIL:** move the app's vector table and flash origin to `0x08020000`. Check that the Renode SIL
  still starts the app ELF directly, without the boot stage.

### `board.py`

- **`flash --usb`:**
  1. Send `dfu` over USB CDC. If the port does not answer, wait for the crash-loop path instead.
  2. Wait for ST's DFU device (VID `0483`, PID `DF11`).
  3. Program with `STM32_Programmer_CLI`, verify, and start the app.
  4. Wait for USB CDC to come back as the success check.
- **Log download** over the USB CDC port.
- **Boot stage:** a separate build target, flashed with the existing ST-Link path.
- **One-time PC setup:** STM32CubeProgrammer installs ST's Windows DFU driver.

### Hazards

- **Safety while flashing:** while the ROM bootloader runs, MCU pins float. `MOTOR1` and `MOTOR2` have
  10 kΩ pulldowns on the power board, so ESCs see no throttle. Servo lines do not, so servos may twitch, and the `PA3`
  pull-up holds `SERVO6` high.
  Flashing never arms the vehicle.
- **Bootloader version:** the V3 pin map notes that bootloader V9.0 can need a second
  reset after power-on, and versions before V9.1 can lock the supply configuration until power is
  removed. Both the ROM bootloader and this firmware use the internal LDO, so the lock should not
  matter. Read the bootloader version on the first board and confirm the app starts after a DFU flash
  with no power cycle.

## Wireless telemetry (J3)

Wireless telemetry comes from an external ESP32-C3 WiFi bridge plugged into J3 TELEM. It removes the telemetry cable during test flights without changing the board.

**Why not on the board:**
- **ExpressLRS:** a 2.4 GHz transmitter a few centimetres from the receiver can desensitise the RC link.
- **Magnetometer:** about 300 mA transmit bursts on 3.3 V would undo the IST8310's quiet-corner placement.
- **Antenna edge:** the antenna needs a board edge with no copper on any layer, and the edges are full.

If the bridge proves useful, move it onboard in a later revision.

- **Module:** a small ESP32-C3 board (XIAO ESP32C3 or similar, about $3 to $5) on a JST-GH lead. Mount it away from the receiver antenna and the GPS.
- **Wiring:** J3 pin 1 `+5V_EXT` to the module's 5 V input, and pin 6 to GND. FC TX (pin 2) goes to module RX, and FC RX (pin 3) to module TX. FC `CTS` (pin 4) goes to module RTS, and FC `RTS` (pin 5) to module CTS. All signals are 3.3 V.
- **Link:**
  - USART6 (`PG14` TX, `PG9` RX, `PG15` CTS, `PG8` RTS, AF7) at 3 Mbaud, 8N1, RTS/CTS on.
  - The ESP32-C3 UART tops out at 5 Mbaud, and the H743 USART6 at about 12.5 Mbit/s. WiFi throughput falls with range, below the UART rate at about 50 to 100 m.
  - If 3 Mbaud is unreliable in the airframe, drop to 2 or 1.5 Mbaud. Both are still several times the 460800 baud debug UART.
- **Bridge firmware:** a transparent UART-to-TCP bridge. The module joins a known network or runs its own access point. The module is flashed over its own USB port, not through the FC.
- **FC firmware:**
  - USART6 is unused today.
  - Add a USART6 transport that carries the same shell, logs and telemetry as USART1 and USB CDC.
  - Transmit through DMA from a ring buffer that drops whole frames when full. A WiFi stall then backs up through CTS into dropped telemetry, never into blocked flight code.
- **Host:** the GUI and `board.py` take a TCP address as an alternative to a COM port.
- **Flashing stays on USB:**
  - Most likely the H743 ROM bootloader has no USART6 port (check AN2606).
  - Taking images over the UART would make the boot stage larger.
  - The VBUS gate is what stops an in-flight reset from entering the bootloader.
  - The `dfu` shell command over the bridge is fine, but the image itself goes over USB-C between flights.
- **Power budget:**
  - `+5V_EXT` is shared by the GPS on J1 (about 50 mA), the ELRS receiver on J2 (up to 170 mA) and the bridge (transmit peaks about 350 mA). That is about 570 mA in total.
  - V3's 43.2 kΩ RILIM set a 544 to 673 mA limit. At that limit, a bridge peak could current-limit the switch and brown out the GPS and RC receiver with it, which is a failsafe.
  - R140 is therefore 24 kΩ (C25769): 989 to 1170 mA over part and 1% resistor tolerance, by TI's RILIM equations. Those equations reproduce the 43.2 kΩ figures exactly.
  - Upstream has room: the power board's TPS5430 electronics rail is rated 3 A, the board itself draws about 530 mA, and the TPS2116 mux is rated 2.5 A.
  - In the bridge firmware, cap transmit power at about 13 to 15 dBm. That cuts peaks to roughly 200 to 250 mA, leaving margin for a high-draw module or receiver.
  - Measure the total on the bench with all three devices running and the bridge transmitting.
- **USB-only power:** up to about 1.7 A with a full `+5V_EXT` load, above the 1.5 A USB-C source V3 specifies. Leave the bridge unplugged when running from USB alone. It isn't needed then, because the shell is on USB CDC.

## Open items

1. **Stack fit:** confirm the outline, H1 to H4 and PB1 against the V3 power board layout before
   ordering.
2. **IST8310 rotation:** the footprint copies JLCPCB's `LGA-16_L3.0-W3.0-P0.50-BL_SQ` rotated so
   pin 1 is top-left; JLC's has pin 1 bottom-left, so expect a 90° or 270° CPL correction. Check it in
   JLCPCB's placement preview at order time. J5 needs the same check.
3. **J5 footprint:** done. `fc_brd:Samtec_FTSH-107-01-L-DV-K_2x07_P1.27mm_Vertical_SMD` follows Samtec's
   recommended layout (Rev H): 2.79 × 0.74 mm pads, rows ±2.035 mm, matching JLC's
   `HDR-SMD_14P-P1.27_FTSH-107-01-L-DV-K`.
4. **Magnetic check:** once built, compare IST8310 readings with motors and servos off and at hover
   current, and confirm the buck and PB1 currents do not shift the field.
5. **Unattended flash test:** on the first board, flash a deliberately crashing app and a hanging app
   over USB, and confirm `board.py` recovers both with no button press.
6. **DRC:** clean, with no violations or warnings (2026-12-15). Fixed in the libraries: the `Design/Lib` BMI323/BMP390 footprints had zero-length courtyard segments and doubled `*` texts, and the IST8310 and J5 footprints were not typed SMD.
7. All V3 open items that concern the MCU, sensors or USB still apply: the STM32H743 datasheet
   review, 3.3 V and MCU thermal checks, and the BN-880 cable pin order.
