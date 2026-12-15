# Flapjack V4: merged MCU and sensor board plan

**Status: schematic started, 2026-12-14.** The schematic is in [`fc_brd/`](fc_brd/); see [schematic](#schematic). No layout yet.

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
| Spare signals | 33 spares through MB1/MB2 | Only J3 TELEM (USART6) is broken out | No connector to carry them; unused MCU pins stay unconnected |
| MCU-to-sensor height | MCU board hangs under the sensor board | Gone | Power-board parts get the full 11.81 mm under the board, with no 3.55 mm zone |

Kept: STM32H743IIT6 (LQFP-176, C89597), BMI323, BMP581, TPS62912 buck, TPS2116 power mux with
T521V hold-up, TPS2553 external port switch, USBLC6 ESD, BOOT0 and RESET buttons, J1 GPS, J2 RC,
J3 TELEM, and PB1 to the power board.

**MCU package.** Stay on LQFP-176 so the V3 pin map and firmware pins carry over unchanged. The
same die in TFBGA-100 (`STM32H743VIH6`, C964146, $8.13) saves about $2 per board. But it needs a
new pin map, BGA fan-out and X-ray, so it is not worth it at this volume.

## Board

- **Outline:** 70 × 70 mm, 4-layer, 1.6 mm, ENIG. 70 × 70 is JLCPCB's Standard PCBA minimum, so
  no rails or panel are needed. Rails would add a $25 engineering fee on 4-layer.
- **Stackup:** JLC04161H-7628 (free). The 90 Ω USB pair geometry in the V3 pin map depends on it.
- **Mechanics, fixed by the V3 power board:**
  - M3 holes and PB1 stay where they are on the V3 sensor board ([`placement.md`](../V3/sensor_brd/placement.md)):
    H1 to H4 at (−3.2, −3.2), (57.2, −3.2), (−3.2, 57.2) and (57.2, 57.2) in V3 MCU coordinates, 12 mm standoffs, PB1 `SFM-115-02-L-D-A` centred at (27.0, 58.0)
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

Only the magnetometer and the debug path change. Every other active pin is as in the V3 pin map.

| Net | MCU pin | V3 | V4 |
|---|---|---|---|
| `BATT_SDA` / `BATT_SCL` | `PF0` / `PF1` | I2C2 to INA226 on the power board | I2C2 shared by the INA226 (0x40) and the IST8310 (0x0C, `CAD0` and `CAD1` strapped to GND). The 2.2 kΩ pull-ups stay |
| `MAG_INT` | `PF3` | MMC5983 interrupt | IST8310 `DRDY` (EXTI3) |
| `MAG_CS` → `MAG_RST` | `PF4` | MMC5983 chip select, 10 kΩ pull-up | IST8310 reset, with a pull-up so it stays out of reset while `PF4` floats |
| `MAG_SCK` / `MAG_MISO` / `MAG_MOSI` | `PE2` / `PE5` / `PE6` | SPI4 | Unused |
| `DBG_TX` / `DBG_RX` | `PB14` / `PB15` | USART1 to the RP2040 probe | USART1 to J5 virtual COM port pins (see [debug connector](#debug-connector-j5)). Keep the `PB15` 10 kΩ pull-up |
| `SWDIO`, `SWCLK`, `SWO`, `NRST` | `PA13`, `PA14`, `PB3`, `NRST` | RP2040 probe | J5 |
| `USB_DP` / `USB_DM` | `PA12` / `PA11` | 0 Ω option from USB-C | USB-C through the USBLC6 and fitted 0 Ω links R115/R116. There is no second route |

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

Estimated parts cost is about $33 per board. The BOM is about 37 part types and 5 leadless parts per
board that need X-ray: BMI323, BMP581, IST8310, TPS62912 and Y1.

| Cost, Standard PCBA | **2 of 5 PCBs assembled (chosen)** | All 5 assembled, for comparison |
|---|---:|---:|
| PCB, 70 × 70 mm 4-layer ENIG | $25 | $25 |
| Assembly: setup, stencil, fixture and handling ($65), 37 part types ($57), X-ray, joints | $140 | $147 |
| Parts, including minimum-order overhead | $72 | $169 |
| Shipping | ~$20 | ~$25 |
| **Total** | **~$257** | **~$366** |

These totals supersede the ~$207 and ~$284 given in chat on 2026-12-14. Those left out the $14.93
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
- **Removed:** MB1/MB2 and the RP2040 probe. The 27 spare MCU pins carry no-connect flags.
- **Changed:** U3 is the W25Q128JVSIQ; U103 is the IST8310 with 100 nF on AVDD (C105) and DVDD (C106)
  and 4.7 µF on C1 (C107); R104 is the `MAG_RST` pull-up; L1 is the WPN4020H on
  `Inductor_SMD:L_Sunlord_SWPA4020S` (the XGL4020 footprint's pads sit inside the WPN terminals).
- **ERC:** no errors. Six warnings remain, all about no-connect flags that the KiCad MCP cannot delete:
  five left floating where the MMC5983 and W25N exposed pad were, and one on `PI9` (`LED_FAULT`),
  carried over from V3. Delete them in eeschema.
- **Stale notes:** some free text still describes V3 (sheet titles, the MMC5983, the RP2040 USB
  jumpers, C28). The MCP cannot delete free text, so `V4:` notes beside them give the current
  design. Delete the stale text in eeschema.
- **No LCSC number:** J1 to J3 and PB1 are hand-soldered, as in V3.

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
- Everything else in the V3 list still applies: single-core H743 target, `PD8`/`PD9` receiver,
  BMP581 driver, INA226 driver, status LEDs, `USB33DEN`, 400 MHz clock tree.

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
  10 kΩ pulldowns on the power board, so ESCs see no throttle. Servo lines do not, so servos may twitch.
  Flashing never arms the vehicle.
- **Bootloader version:** the V3 pin map notes that bootloader V9.0 can need a second
  reset after power-on, and versions before V9.1 can lock the supply configuration until power is
  removed. Both the ROM bootloader and this firmware use the internal LDO, so the lock should not
  matter. Read the bootloader version on the first board and confirm the app starts after a DFU flash
  with no power cycle.

## Open items

1. **Stack fit:** confirm the outline, H1 to H4 and PB1 against the V3 power board layout before
   routing.
2. **IST8310 land pattern:** the datasheet has none, so the footprint copies JLCPCB's own
   (`LGA-16_L3.0-W3.0-P0.50-BL_SQ`), rotated 90° so pin 1 is top-left. Check the rotation in JLCPCB's
   placement preview, and set the footprint's type to SMD on the board (the library file lacks it).
3. **J5 footprint:** the schematic uses KiCad's generic `PinHeader_2x07_P1.27mm_Vertical_SMD`.
   Check it against Samtec's FTSH-107-01-L-DV-K drawing, or draw an exact one, before layout.
4. **Magnetic check:** once built, compare IST8310 readings with motors and servos off and at hover
   current, and confirm the buck and PB1 currents do not shift the field.
5. **Unattended flash test:** on the first board, flash a deliberately crashing app and a hanging app
   over USB, and confirm `board.py` recovers both with no button press.
6. All V3 open items that concern the MCU, sensors or USB still apply: the STM32H743 datasheet
   review, 3.3 V and MCU thermal checks, and the BN-880 cable pin order.
