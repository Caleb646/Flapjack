# Flapjack V3 MB1/MB2 Header Pinout, Reordered

**Status: superseded 2026-12-04.** The MB1 and MB2 tables in [pinmap.md](pinmap.md) are authoritative;
this file is kept only for its history. It was written for the LQFP208 draft. Do not use it.

**Original status: draft, 2026-11-27.** This file replaces the MB1 and MB2 tables in
[pinmap.md](pinmap.md) and the `Connector` column of its MCU pin map tables. Everything else in
pinmap.md still applies.

**Why:** in pinmap.md the header order does not follow the order the signals leave the MCU, so
about 340 pairs of traces must cross between the LQFP and the headers. With roughly 1.5 mm between
the MCU leads and each header, there is no room for the vias those crossings need. In this order,
no traces cross.

## What changed

- **Same signals, same pin count.** All 78 signals, 34 `GND`, 4 `+5V`, and 4 `+3V3` are kept. Only
  their positions changed.
- **One header move:** `SWDIO` (PA13, pin 151) and `SWCLK` (PA14, pin 165) move from MB1 to MB2,
  because both pins are on the MB2 half of the MCU. `SWO`, `NRST`, and `BOOT0` stay on MB1, so
  the sensor-board debug probe now connects to both headers. MB1 carries 37 signals and MB2 carries 41.
- **Power ends unchanged.** MB1 is `+5V` at pins 1–2 and `+3V3` at 59–60. MB2 is the reverse.
  Pins 3, 4, 57, and 58 stay `GND` on both. The 180° rotation backstop in pinmap.md still holds.

## Ordering rules

Orientation is the same as pinmap.md: looking down at the MCU board, MCU pin 1 at top left, MB1 on
the left, MB2 on the right, column 1 (pins 1 and 2) at the top, odd pins on the outer row.

1. **Follow the package outline.** From top to bottom, MB1 takes the left half of the MCU's top
   edge (pins 189 to 196), then the left side (2 to 47), then the left half of the bottom edge
   (54 to 77). MB2 mirrors this: the right half of the top edge (188 down to 165), the right side
   (151 down to 105), then the right half of the bottom edge (104 down to 78). The split between
   the headers falls at one point on each edge, between pins 188 and 189 on the top and between 77
   and 78 on the bottom, so no trace crosses another header's traces.
2. **Signals first on the inner row.** Every inner (even) pin in columns 3 to 28 is a signal, so
   it can run straight to the MCU on the top layer. The remaining signals use outer pins and need a
   via or a trace between inner-row pads (0.53 mm gaps).
3. **Ground on the outer row.** The `GND` pins in columns 3 to 28 are all outer-row pins, spaced
   evenly, so their vias stay at the board edge and out of the routing channel. Every signal is
   within one column of a `GND` pin.

The order within one column does not cause crossings, because both pins are the same distance down
the header.

## MB1: MCU to sensor board, left header

`LQFP` is the MCU pin number.

| Pin | Net | LQFP | LQFP | Net | Pin |
|---:|---|---:|---:|---|---:|
| 1 | `+5V` |  |  | `+5V` | 2 |
| 3 | `GND` |  |  | `GND` | 4 |
| 5 | `GND` |  | 189 | `SWO` | 6 |
| 7 | `SP_T3C2` | 191 | 190 | `SP_T3C1` | 8 |
| 9 | `GND` |  | 194 | `BOOT0` | 10 |
| 11 | `GPS_SDA` | 196 | 195 | `GPS_SCL` | 12 |
| 13 | `GND` |  | 2 | `LED_CM7` | 14 |
| 15 | `LED_FAULT` | 4 | 3 | `LED_CM4` | 16 |
| 17 | `GND` |  | 22 | `BATT_SDA` | 18 |
| 19 | `GND` |  | 23 | `BATT_SCL` | 20 |
| 21 | `MAG_INT` | 25 | 24 | `BATT_ALERT` | 22 |
| 23 | `GND` |  | 26 | `MAG_CS` | 24 |
| 25 | `BARO_SCK` | 31 | 30 | `BARO_CS` | 26 |
| 27 | `GND` |  | 32 | `BARO_MISO` | 28 |
| 29 | `GND` |  | 33 | `BARO_MOSI` | 30 |
| 31 | `NRST` | 37 | 34 | `BARO_INT` | 32 |
| 33 | `GND` |  | 38 | `SP_ADC1` | 34 |
| 35 | `SP_ADC3` | 40 | 39 | `SP_ADC2` | 36 |
| 37 | `GND` |  | 41 | `SP_ADC4` | 38 |
| 39 | `SERVO3` | 46 | 45 | `SERVO1` | 40 |
| 41 | `GND` |  | 47 | `PWM_SP1` | 42 |
| 43 | `GND` |  | 54 | `PWM_SP2` | 44 |
| 45 | `IMU_MISO` | 59 | 58 | `IMU_SCK` | 46 |
| 47 | `GND` |  | 60 | `IMU_MOSI` | 48 |
| 49 | `IMU_INT` | 62 | 61 | `IMU_CS` | 50 |
| 51 | `GND` |  | 63 | `SP_T3C3` | 52 |
| 53 | `SP_U7_RX` | 76 | 64 | `SP_T3C4` | 54 |
| 55 | `GND` |  | 77 | `SP_U7_TX` | 56 |
| 57 | `GND` |  |  | `GND` | 58 |
| 59 | `+3V3` |  |  | `+3V3` | 60 |

## MB2: MCU to sensor board, right header

| Pin | Net | LQFP | LQFP | Net | Pin |
|---:|---|---:|---:|---|---:|
| 1 | `+3V3` |  |  | `+3V3` | 2 |
| 3 | `GND` |  |  | `GND` | 4 |
| 5 | `SP_U6_TX` | 185 | 188 | `SP_U6_CTS` | 6 |
| 7 | `GND` |  | 184 | `SP_GPIO4` | 8 |
| 9 | `SP_U6_RX` | 180 | 183 | `SP_GPIO3` | 10 |
| 11 | `GND` |  | 177 | `SP_GPIO2` | 12 |
| 13 | `GPS_TX` | 175 | 176 | `GPS_RX` | 14 |
| 15 | `GND` |  | 174 | `SP_GPIO1` | 16 |
| 17 | `SP_CAN1_TX` | 171 | 172 | `SP_SD_CMD` | 18 |
| 19 | `SP_SD_CK` | 169 | 170 | `SP_CAN1_RX` | 20 |
| 21 | `GND` |  | 168 | `SP_SD_D3` | 22 |
| 23 | `SWCLK` | 165 | 167 | `SP_SD_D2` | 24 |
| 25 | `GND` |  | 151 | `SWDIO` | 26 |
| 27 | `USB_DM` | 149 | 150 | `USB_DP` | 28 |
| 29 | `GND` |  | 147 | `USB_VBUS` | 30 |
| 31 | `SP_SD_D0` | 144 | 145 | `SP_SD_D1` | 32 |
| 33 | `SERVO2` | 142 | 143 | `SERVO4` | 34 |
| 35 | `GND` |  | 138 | `SP_U6_RTS` | 36 |
| 37 | `SP_T4C3` | 115 | 116 | `SP_T4C4` | 38 |
| 39 | `GND` |  | 106 | `RC_RX` | 40 |
| 41 | `DBG_RX` | 104 | 105 | `RC_TX` | 42 |
| 43 | `SP_CAN2_TX` | 102 | 103 | `DBG_TX` | 44 |
| 45 | `GND` |  | 101 | `SP_CAN2_RX` | 46 |
| 47 | `MOTOR1` | 92 | 95 | `MOTOR2` | 48 |
| 49 | `GND` |  | 85 | `MAG_MOSI` | 50 |
| 51 | `MAG_SCK` | 83 | 84 | `MAG_MISO` | 52 |
| 53 | `GND` |  | 82 | `SP_SPI3_CS1` | 54 |
| 55 | `SP_SPI3_CS3` | 78 | 81 | `SP_SPI3_CS2` | 56 |
| 57 | `GND` |  |  | `GND` | 58 |
| 59 | `+5V` |  |  | `+5V` | 60 |

## MCU part

The order depends only on where each pin sits on the LQFP208. The KiCad 10 symbol library gives
the same pin number for every port used here on the `STM32H745BITx` and the `STM32H747BITx`, so
this table holds for either part. On a single-core `STM32H743BITx`, the numbers shift by up to 6,
but the order around the package is the same, so this header order still holds. The table's `LQFP`
numbers would need updating, and `PB13` to `PB15` would move from the bottom edge to the right side,
next to the same corner.

## Open items

1. **Other MCU-board branch.** That layout was routed to the pinmap.md order. Its header nets need
   to be reassigned to this table and the escape routing redone.
2. **Sensor board.** Update the MB1/MB2 socket nets to match. The debug probe now picks up `SWDIO`
   and `SWCLK` from MB2.
3. **Signal-integrity check.** `USB_DM` and `USB_DP` share column 14. The SPI clocks (`BARO_SCK`,
   `IMU_SCK`, `MAG_SCK`, `SP_SD_CK`) each have a `GND` pin in their own or the next column. Confirm
   that this is enough once the clock rates are set.
