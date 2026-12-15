# Flapjack V4: merged MCU and sensor board plan

**Status: plan, 2026-12-14.** No schematic or layout exists yet.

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
| Debug probe | RP2040 probe on the sensor board | Debug connector for the bench STLINK-V3 (SWD, `NRST`, `SWO`, and its virtual COM port on `USART1`) | Removes the RP2040, its flash, crystal, gate drivers and BOOTSEL: about 12 part types |
| USB-C data | To the RP2040, 0 Ω option to the STM32 | Straight to STM32 OTG FS (`PA11`/`PA12`) | Keeps ROM DFU with no probe |
| Log flash | W25N01GV 1 Gbit SPI NAND, WSON-8 | W25Q128JVSIQ 128 Mbit NOR, SOIC-8 (C97521, Basic, $2.08, 88,992 in stock) | $6.80 less per board and no X-ray. Holds about 7 minutes of logs at the estimated 40 kB/s, enough for hover tests |
| 3.3 V inductor | Coilcraft XGL4020-222MEC, $4.98 | A stocked shielded 2.2 µH part, chosen at schematic time | About $4.50 per board |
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
  the airframe still fit. Put the debug connector on an edge that an STLINK cable can reach when the
  board is installed.

## Pin changes from V3

Only the magnetometer and the debug path change. Every other active pin is as in the V3 pin map.

| Net | MCU pin | V3 | V4 |
|---|---|---|---|
| `BATT_SDA` / `BATT_SCL` | `PF0` / `PF1` | I2C2 to INA226 on the power board | I2C2 shared by the INA226 (0x40) and the IST8310 (0x0C to 0x0F, set by its address pins). The 2.2 kΩ pull-ups stay |
| `MAG_INT` | `PF3` | MMC5983 interrupt | IST8310 `DRDY` (EXTI3) |
| `MAG_CS` → `MAG_RST` | `PF4` | MMC5983 chip select, 10 kΩ pull-up | IST8310 reset, with a pull-up so it stays out of reset while `PF4` floats |
| `MAG_SCK` / `MAG_MISO` / `MAG_MOSI` | `PE2` / `PE5` / `PE6` | SPI4 | Unused |
| `DBG_TX` / `DBG_RX` | `PB14` / `PB15` | USART1 to the RP2040 probe | USART1 to the debug connector's virtual COM port pins. Keep the `PB15` 10 kΩ pull-up |
| `SWDIO`, `SWCLK`, `SWO`, `NRST` | `PA13`, `PA14`, `PB3`, `NRST` | RP2040 probe | Debug connector |
| `USB_DP` / `USB_DM` | `PA12` / `PA11` | 0 Ω option from USB-C | USB-C through the USBLC6, no option resistors |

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
| USB4105-GF-A-120 | USB-C receptacle | C5184243 | $1.06 | 6,448 |
| 2.2 µH inductor | 3.3 V buck | To choose | about $0.60 | — |

Estimated parts cost is about $29 per board. The BOM is about 36 part types and 5 leadless parts per
board that need X-ray: BMI323, BMP581, IST8310, TPS62912 and Y1.

| Cost, Standard PCBA | **2 of 5 PCBs assembled (chosen)** | All 5 assembled, for comparison |
|---|---:|---:|
| PCB, 70 × 70 mm 4-layer ENIG | $25 | $25 |
| Assembly: setup, stencil, fixture and handling ($65), 36 part types ($55), X-ray, joints | $138 | $145 |
| Parts, including minimum-order overhead | $64 | $150 |
| Shipping | ~$20 | ~$25 |
| **Total** | **~$247** | **~$345** |

These totals supersede the ~$207 and ~$284 given in chat on 2026-12-14. Those left out the $14.93
Standard handling fee and assumed fewer part types. JLCPCB coupons usually take $15 to $20 off.

The order is 5 bare PCBs with 2 assembled. The other 3 stay bare for later assembly or rework, and
assembling them later pays the fixed assembly fees again.

**Cost levers, in order of size:**
1. Fewer part types, at $1.53 each: merge resistor values (LED resistors to one value), use one LED
   color, and drop parts whose only job was the RP2040 probe.
2. Recheck the part count after the schematic: each removed type saves $1.53.

**Not included:** the V3 power board, and user-supplied parts per set: the `SFM-115-02-L-D-A` PB1
socket ($4.96), three JST-GH headers, and the debug connector if JLCPCB does not stock it.

## Firmware changes

These replace the V3 list where they differ. No `flapjack_v3` target exists yet, so write one board
target for V4 and do not build V3 first.

- **Magnetometer:** add an IST8310 driver on I2C2 beside `Firmware/drivers/mag/mmc5983.c`, selected
  through the driver profile. It shares I2C2 with the INA226 driver, so both need one bus owner or a lock.
- **Flash:** the driver becomes a W25Q128JV NOR driver on SPI2 (`PI0` to `PI3`): 3-byte addressing,
  256-byte page program, 4 KB / 64 KB erase, and no bad-block handling. `Firmware/drivers/st/flash/`
  is written against the W25N01GW NAND header and needs rewriting.
- **Debug UART:** unchanged on USART1. Check the 3 Mbaud log-download target against the STLINK-V3
  virtual COM port's maximum.
- **USB:** ROM DFU works with no firmware. A USB CDC console is optional and not needed for V4.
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

**Still needed:**
1. **Debug connector:** match the bench STLINK-V3 model. A 2×7 1.27 mm STDC14 header carries SWD,
   `SWO`, `NRST` and the virtual COM port in one cable; a Tag-Connect footprint costs nothing to fit.

## Open items

1. **Stack fit:** confirm the outline, H1 to H4 and PB1 against the V3 power board layout before
   routing.
2. **IST8310 datasheet review:** address pins, reset and `DRDY` behaviour, required decoupling, and
   the land pattern.
3. **Buck inductor:** choose a stocked shielded 2.2 µH part. Check saturation current and DCR against the
   TPS62912 datasheet, and recheck output-capacitor stability.
4. **Magnetic check:** once built, compare IST8310 readings with motors and servos off and at hover
   current, and confirm the buck and PB1 currents do not shift the field.
5. All V3 open items that concern the MCU, sensors or USB still apply: the STM32H743 datasheet
   review, 3.3 V and MCU thermal checks, and the BN-880 cable pin order.
