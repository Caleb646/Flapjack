# Flapjack V3 Pin Map and Connector Pinouts

**Status: draft, 2026-12-03.** MCU: STM32H743IIT6 (LQFP176, single core).

Every pin and alternate function below was checked against ST's CubeMX database for this exact
package. Bootloader rules were checked against AN2606 Rev 71, whose STM32H74xxx/75xxx section
covers this part. The STM32H743 datasheet (DS12110) and reference manual (RM0433) have not been
reviewed yet; values that depend on them are marked **unconfirmed**.

The MCU changed from the STM32H747BIT6 because it had no stock. Every signal kept its port pin,
so MB1, MB2, and the sensor board are unchanged. Only LQFP pin numbers and supply pins differ.

IMU, baro, debug UART, GPS UART, servo, and motor pins the firmware already uses are unchanged.
The magnetometer moves from shared SPI5 to its own SPI4 bus.
External flash becomes 1 Gbit SPI NAND on SPI2. The receiver moves to `PD8`/`PD9` on the same USART3 because the
ROM bootloader listens on its old `PB11` input. Nine [open items](#open-items) remain.

MB1 and MB2 were re-pinned on 2026-12-03 so that routing to the headers is achievable. On the MCU board, each
header now takes its signals in the order they leave the LQFP. On the sensor board, each signal lands on
the side nearest its part. The magnetometer bus moved to `PE2`/`PE5`/`PE6`, beside MB1 and the MMC5983, and
`LED_FAULT` moved to `PI9`. No other port pin changed.

On 2026-12-04 the header pins were reassigned again, with no port-pin changes. Each inner row (even pins, facing the
MCU) carries 26 consecutive signals in LQFP order, including every SPI bus, so those signals escape straight
toward the MCU on F.Cu. The outer row alternates `GND` with the 13 slow signals (LEDs, `BOOT0`, `NRST`,
ADC, and spare UART/CAN chip selects). Each outer-row `GND` pad has its own via to In1 at the board edge.

## Stack

```text
TOP     Sensor board, 2-layer: IMU, baro, USB-C, debug probe, GPS/RC, LEDs, buttons
          |  MB1 + MB2: two keyed, shrouded 2x30 1.27 mm headers, 120 pins
MIDDLE  MCU board, 4-layer, 54 x 54 mm, all parts on its top side
          |  air gap
BOTTOM  Power board, 4-layer: XT60, shunt, INA226, regulators, servo and ESC connectors

Sensor board to power board: PB1, one keyed, shrouded 2x15 1.27 mm connector beside the MCU board
```

Connector budget: 78 signals (45 active, 33 spare), 4 `+5V`, 4 `+3V3`, 34 `GND`.

**Orientation.** Pin numbers are defined looking down at the top of the MCU board, with MCU pin 1
at the top left. MB1 is on the left and MB2 on the right, with column 1 (pins 1 and 2) at the top.
Odd pins are the outer row. The mating parts on the underside of the sensor board must connect
pin 1 to pin 1, so check the flipped footprints with a printed 1:1 layout before ordering.

**Assembly protection.** All three headers are keyed and shrouded, and the MCU board's two mounting
screws are placed asymmetrically so it fits only one way. As a backstop, MB1 and MB2 have opposite
power ends, so an MCU board forced in rotated 180° still connects 5 V to 5 V and 3.3 V to 3.3 V.

**MCU board placement (top view, board origin at its top-left corner).** MB1 centre (4.5, 27.0), MB2
centre (49.5, 27.0). Each header sits 0.5 mm in from where the outline alone would allow, so a column of escape
vias fits outside its outer pad row. M2 holes at (3.5, 3.0) and (48.0, 51.0); the second is 2.5 mm off the 180°
image of the first. The sensor-board sockets and its two M2 holes must mirror these positions. The
3.3 V buck sits in the bottom-right corner, so put the MMC5983 at the opposite (top-left) end of
the sensor board.

## SPI buses

| Bus | Device | SCK / MISO / MOSI | Chip select |
|---|---|---|---|
| SPI1 | BMI323 IMU | `PA5` / `PA6` / `PA7` | `PC4` |
| SPI2 | W25N01GV flash | `PI1` / `PI2` / `PI3` | `PI0` |
| SPI4 | MMC5983 magnetometer | `PE2` / `PE5` / `PE6` | `PF4` |
| SPI5 | BMP581 baro | `PF7` / `PF8` / `PF9` | `PF6` |
| SPI3 (spare) | Unassigned | `PC10` / `PC11` / `PC12` | `PE11`, `PE10`, `PE9` |

Spare SPI3 shares its three bus pins with the spare microSD lines, so a future sensor board can use one or the other.

## Connector parts

Board-to-board connectors are Samtec Tiger Eye: shrouded, polarized, and rated from -55 to +125 °C.

| Ref | Header (lower board) | Socket (sensor board underside) | Mated height | Header size |
|---|---|---|---:|---|
| MB1, MB2 | `TFM-130-02-L-D-A` on MCU board | `SFM-130-02-L-D-A` | 6.35 mm | 41.28 × 5.72 mm |
| PB1 | `TFM-115-32-L-D-A` on power board | `SFM-115-02-L-D-A` | 11.81 mm | 22.23 × 5.72 mm |

- **Stack height:** see [Stack clearance](#stack-clearance) for the height budget and standoffs.
- **Current:** distributors list 3.2 A per contact and Samtec lists 3.7 A with two pins powered. The estimated load is about 0.4 A per `+5V_PWR` pin on PB1 and 0.15 A per `+3V3` pin on MB1 and MB2.
- **Assembly:** the `-A` suffix adds board alignment pins. For machine placement, confirm the matching `-P-TR` pick-and-place, tape-and-reel variants when ordering.

| Ref | PCB header | Cable housing | Contacts |
|---|---|---|---|
| J1 GPS, J3 TELEM | JST `SM06B-GHS-TB` | `GHR-06V-S` | `SSHL-002T-P0.2` |
| J2 RC | JST `SM04B-GHS-TB` | `GHR-04V-S` | `SSHL-002T-P0.2` |
| ESC1, ESC2 | JST `SM02B-GHS-TB` | `GHR-02V-S` | `SSHL-002T-P0.2` |

JST-GH is latching and rated 1 A per circuit with 26 AWG wire.

## Stack clearance

The worst-case space under the MCU board is 3.55 mm: 11.81 mm PB1 height, minus 6.50 mm for MB1
and MB2 with solder paste, minus a 1.76 mm MCU board (1.6 mm + 10%). The space outside the MCU
board is 11.81 mm.

| Power-board part | Height | Location | Clearance | Result |
|---|---:|---|---:|---|
| TPS5430 | 1.66 mm | Under MCU board | 1.89 mm | OK |
| `10TPE220ML` POSCAP | 2.87 mm | Under MCU board | 0.68 mm | OK |
| `SRP7050TA-150M` inductor | 5.0 mm max | Outside MCU board | 6.81 mm | **Keep out from under MCU board** |
| `B560C-13-F`, `5.0SMDJ26A` | 2.62 mm max | Under MCU board | 0.93 mm | OK |
| `XT60PW-M` | 8.78 mm | Outside MCU board | 3.03 mm | OK |
| `EEH-ZA1H101P`, `EEE-FK1H221GP` | 10.5 mm max | Outside MCU board | 1.31 mm | OK |
| Right-angle servo header | 3.02 mm | Board edge | 8.79 mm | OK |
| Vertical servo header with plug | Over 11.81 mm | Any | None | **Does not fit** |

- **Standoffs:** use 12 mm M3 between the sensor and power boards, and 6.5 mm M2 between the MCU and sensor boards. Do not use shorter standoffs, because they would force the connectors past their mated height.
- **MCU board screws:** keep power-board parts away from the two M2 screw heads under the MCU board.
- **Height sources:** the TPS5430, POSCAP, and XT60 come from the project's 3D models. The inductor, catch diode, and TVS use manufacturer maximums. The bulk capacitors use Panasonic's 10.2 ± 0.3 mm FK drawing and DigiKey's 10.5 mm hybrid listing. Mated heights vary with solder paste, so measure them on the first assembled boards.

## MB1: MCU to sensor board, left header

| Pin | Net | Net | Pin |
|---:|---|---|---:|
| 1 | `+5V` | `+5V` | 2 |
| 3 | `GND` | `GND` | 4 |
| 5 | `GND` | `SP_GPIO1` | 6 |
| 7 | `BOOT0` | `SP_T3C1` | 8 |
| 9 | `GND` | `SP_T3C2` | 10 |
| 11 | `SP_GPIO4` | `MAG_SCK` | 12 |
| 13 | `GND` | `MAG_MISO` | 14 |
| 15 | `SP_GPIO3` | `MAG_MOSI` | 16 |
| 17 | `GND` | `BATT_SDA` | 18 |
| 19 | `SP_GPIO2` | `BATT_SCL` | 20 |
| 21 | `GND` | `MAG_INT` | 22 |
| 23 | `LED_CM7` | `MAG_CS` | 24 |
| 25 | `GND` | `BARO_CS` | 26 |
| 27 | `LED_CM4` | `BARO_SCK` | 28 |
| 29 | `GND` | `BARO_MISO` | 30 |
| 31 | `LED_FAULT` | `BARO_MOSI` | 32 |
| 33 | `GND` | `BARO_INT` | 34 |
| 35 | `BATT_ALERT` | `SERVO1` | 36 |
| 37 | `GND` | `SERVO3` | 38 |
| 39 | `NRST` | `PWM_SP1` | 40 |
| 41 | `GND` | `PWM_SP2` | 42 |
| 43 | `SP_ADC1` | `IMU_SCK` | 44 |
| 45 | `GND` | `IMU_MISO` | 46 |
| 47 | `SP_ADC2` | `IMU_MOSI` | 48 |
| 49 | `GND` | `IMU_CS` | 50 |
| 51 | `SP_ADC3` | `IMU_INT` | 52 |
| 53 | `GND` | `SP_T3C3` | 54 |
| 55 | `SP_ADC4` | `SP_T3C4` | 56 |
| 57 | `GND` | `GND` | 58 |
| 59 | `+3V3` | `+3V3` | 60 |

## MB2: MCU to sensor board, right header

| Pin | Net | Net | Pin |
|---:|---|---|---:|
| 1 | `+3V3` | `+3V3` | 2 |
| 3 | `GND` | `GND` | 4 |
| 5 | `GND` | `GPS_SDA` | 6 |
| 7 | `SP_U6_CTS` | `GPS_SCL` | 8 |
| 9 | `GND` | `SWO` | 10 |
| 11 | `SP_U6_TX` | `GPS_RX` | 12 |
| 13 | `GND` | `GPS_TX` | 14 |
| 15 | `SP_U6_RX` | `SP_SD_CMD` | 16 |
| 17 | `GND` | `SP_SD_CK` | 18 |
| 19 | `SP_CAN1_TX` | `SP_SD_D3` | 20 |
| 21 | `GND` | `SP_SD_D2` | 22 |
| 23 | `SP_CAN1_RX` | `SWCLK` | 24 |
| 25 | `GND` | `SWDIO` | 26 |
| 27 | `USB_VBUS` | `USB_DP` | 28 |
| 29 | `GND` | `USB_DM` | 30 |
| 31 | `SP_U6_RTS` | `SP_SD_D1` | 32 |
| 33 | `GND` | `SP_SD_D0` | 34 |
| 35 | `RC_RX` | `SERVO4` | 36 |
| 37 | `GND` | `SERVO2` | 38 |
| 39 | `RC_TX` | `SP_T4C4` | 40 |
| 41 | `GND` | `SP_T4C3` | 42 |
| 43 | `SP_CAN2_TX` | `DBG_RX` | 44 |
| 45 | `GND` | `DBG_TX` | 46 |
| 47 | `SP_CAN2_RX` | `MOTOR2` | 48 |
| 49 | `GND` | `MOTOR1` | 50 |
| 51 | `SP_SPI3_CS1` | `SP_SPI3_CS3` | 52 |
| 53 | `GND` | `SP_U7_TX` | 54 |
| 55 | `SP_SPI3_CS2` | `SP_U7_RX` | 56 |
| 57 | `GND` | `GND` | 58 |
| 59 | `+5V` | `+5V` | 60 |

## PB1: Sensor board to power board

2x15, 1.27 mm. `+5V_PWR` is the electronics rail from the power board. It feeds the USB power mux
on the sensor board, whose output is the `+5V` net on MB1 and MB2. J1 GPS, J2 RC, and J3 TELEM use `+5V_EXT` from a
current-limited switch.
`+3V3` comes from the MCU board and powers only the INA226. Ground separates the two rails, and
neither rail reaches a signal pin if this header is rotated or offset by one column.

| Pin | Net | Net | Pin |
|---:|---|---|---:|
| 1 | `+5V_PWR` | `GND` | 2 |
| 3 | `+5V_PWR` | `SERVO1` | 4 |
| 5 | `+5V_PWR` | `SERVO2` | 6 |
| 7 | `GND` | `MOTOR1` | 8 |
| 9 | `BATT_SDA` | `GND` | 10 |
| 11 | `BATT_SCL` | `GND` | 12 |
| 13 | `BATT_ALERT` | `GND` | 14 |
| 15 | `SERVO3` | `PWM_SP1` | 16 |
| 17 | `SERVO4` | `PWM_SP2` | 18 |
| 19 | `MOTOR2` | `GND` | 20 |
| 21 | `GND` | `GND` | 22 |
| 23 | `GND` | `GND` | 24 |
| 25 | `GND` | `GND` | 26 |
| 27 | `GND` | `GND` | 28 |
| 29 | `+3V3` | `GND` | 30 |

## MCU pin map: active signals

| Net | MCU pin | LQFP | Function | Connector | Goes to | Firmware |
|---|---|---:|---|---|---|---|
| `BARO_CS` | PF6 | 24 | GPIO | MB1.26 | BMP581 | Unchanged |
| `BARO_INT` | PF10 | 28 | EXTI10 | MB1.34 | BMP581 | Unchanged |
| `BARO_MISO` | PF8 | 26 | SPI5_MISO (AF5) | MB1.30 | BMP581 | Unchanged |
| `BARO_MOSI` | PF9 | 27 | SPI5_MOSI (AF5) | MB1.32 | BMP581 | Unchanged |
| `BARO_SCK` | PF7 | 25 | SPI5_SCK (AF5) | MB1.28 | BMP581 | Unchanged |
| `BATT_ALERT` | PF2 | 18 | EXTI2 | MB1.35 | PB1 to INA226 | New |
| `BATT_SCL` | PF1 | 17 | I2C2_SCL (AF4) | MB1.20 | PB1 to INA226 | New |
| `BATT_SDA` | PF0 | 16 | I2C2_SDA (AF4) | MB1.18 | PB1 to INA226 | New |
| `DBG_RX` | PB15 | 95 | USART1_RX (AF4) | MB2.44 | Debug probe UART | Unchanged |
| `DBG_TX` | PB14 | 94 | USART1_TX (AF4) | MB2.46 | Debug probe UART | Unchanged |
| `GPS_SCL` | PB8 | 167 | I2C1_SCL (AF4) | MB2.8 | J1 GPS compass | New |
| `GPS_SDA` | PB9 | 168 | I2C1_SDA (AF4) | MB2.6 | J1 GPS compass | New |
| `GPS_RX` | PD6 | 150 | USART2_RX (AF7) | MB2.12 | J1 GPS | Unchanged |
| `GPS_TX` | PD5 | 147 | USART2_TX (AF7) | MB2.14 | J1 GPS | Unchanged |
| `IMU_CS` | PC4 | 54 | GPIO | MB1.50 | BMI323 | Unchanged |
| `IMU_INT` | PC5 | 55 | EXTI5 | MB1.52 | BMI323 | Unchanged |
| `IMU_MISO` | PA6 | 52 | SPI1_MISO (AF5) | MB1.46 | BMI323 | Unchanged |
| `IMU_MOSI` | PA7 | 53 | SPI1_MOSI (AF5) | MB1.48 | BMI323 | Unchanged |
| `IMU_SCK` | PA5 | 51 | SPI1_SCK (AF5) | MB1.44 | BMI323 | Unchanged |
| `LED_CM4` | PE4 | 3 | GPIO | MB1.27 | Status LED | New |
| `LED_CM7` | PE3 | 2 | GPIO | MB1.23 | Status LED | New |
| `LED_FAULT` | PI9 | 11 | GPIO | MB1.31 | Status LED | New |
| `MAG_CS` | PF4 | 20 | GPIO | MB1.24 | MMC5983 | Unchanged |
| `MAG_INT` | PF3 | 19 | EXTI3 | MB1.22 | MMC5983 | Unchanged |
| `MAG_MISO` | PE5 | 4 | SPI4_MISO (AF5) | MB1.14 | MMC5983 | New |
| `MAG_MOSI` | PE6 | 5 | SPI4_MOSI (AF5) | MB1.16 | MMC5983 | New |
| `MAG_SCK` | PE2 | 1 | SPI4_SCK (AF5) | MB1.12 | MMC5983 | New |
| `MOTOR1` | PH6 | 83 | TIM12_CH1 (AF2) | MB2.50 | PB1 to power board | Unchanged |
| `MOTOR2` | PH9 | 86 | TIM12_CH2 (AF2) | MB2.48 | PB1 to power board | Unchanged |
| `PWM_SP1` | PA2 | 42 | TIM5_CH3 (AF2) | MB1.40 | PB1 to power board | Spare |
| `PWM_SP2` | PA3 | 47 | TIM5_CH4 (AF2) | MB1.42 | PB1 to power board | Spare |
| `SERVO1` | PA0 | 40 | TIM5_CH1 (AF2) | MB1.36 | PB1 to power board | Unchanged |
| `SERVO3` | PA1 | 41 | TIM5_CH2 (AF2) | MB1.38 | PB1 to power board | New |
| `SERVO2` | PC6 | 115 | TIM8_CH1 (AF3) | MB2.38 | PB1 to power board | Unchanged |
| `SERVO4` | PC7 | 116 | TIM8_CH2 (AF3) | MB2.36 | PB1 to power board | New |
| `RC_RX` | PD9 | 97 | USART3_RX (AF7) | MB2.35 | J2 RC | Moved |
| `RC_TX` | PD8 | 96 | USART3_TX (AF7) | MB2.39 | J2 RC | Moved |
| `BOOT0` | BOOT0 | 166 | Dedicated | MB1.7 | Button on sensor board | New |
| `NRST` | NRST | 31 | Dedicated | MB1.39 | Debug probe, buttons | New |
| `SWCLK` | PA14 | 137 | DEBUG_JTCK-SWCLK (AF0) | MB2.24 | Debug probe, buttons | New |
| `SWDIO` | PA13 | 124 | DEBUG_JTMS-SWDIO (AF0) | MB2.26 | Debug probe, buttons | New |
| `SWO` | PB3 | 161 | DEBUG_JTDO-SWO (AF0) | MB2.10 | Debug probe, buttons | New |
| `USB_DM` | PA11 | 122 | USB_OTG_FS_DM (AF10) | MB2.30 | USB-C (0 Ω option) | New |
| `USB_DP` | PA12 | 123 | USB_OTG_FS_DP (AF10) | MB2.28 | USB-C (0 Ω option) | New |
| `USB_VBUS` | PA9 | 120 | USB_OTG_FS_VBUS | MB2.27 | USB-C (0 Ω option) | New |

## MCU pin map: spare signals

Spares reach the sensor board through MB1 and MB2. A sensor-board revision can use them without
changing the MCU board. All interrupt-capable pins use different EXTI line numbers, which the
firmware's EXTI dispatcher requires.

| Net | MCU pin | LQFP | Function | Connector | Goes to | Firmware |
|---|---|---:|---|---|---|---|
| `SP_ADC1` | PC0 | 32 | ADC3_INP10 | MB1.43 | Spare ADC | Spare |
| `SP_ADC2` | PC1 | 33 | ADC3_INP11 | MB1.47 | Spare ADC | Spare |
| `SP_ADC3` | PC2_C | 34 | ADC3_INP0 | MB1.51 | Spare ADC | Spare |
| `SP_ADC4` | PC3_C | 35 | ADC3_INP1 | MB1.55 | Spare ADC | Spare |
| `SP_CAN1_RX` | PD0 | 142 | FDCAN1_RX (AF9) | MB2.23 | Spare CAN | Spare |
| `SP_CAN1_TX` | PD1 | 143 | FDCAN1_TX (AF9) | MB2.19 | Spare CAN | Spare |
| `SP_CAN2_RX` | PB12 | 92 | FDCAN2_RX (AF9) | MB2.47 | Spare CAN | Spare |
| `SP_CAN2_TX` | PB13 | 93 | FDCAN2_TX (AF9) | MB2.43 | Spare CAN | Spare |
| `SP_GPIO1` | PD4 | 146 | EXTI4 | MB1.6 | Spare GPIO/EXTI | Spare |
| `SP_GPIO2` | PD7 | 151 | EXTI7 | MB1.19 | Spare GPIO/EXTI | Spare |
| `SP_GPIO3` | PG12 | 155 | EXTI12 | MB1.15 | Spare GPIO/EXTI | Spare |
| `SP_GPIO4` | PG13 | 156 | EXTI13 | MB1.11 | Spare GPIO/EXTI | Spare |
| `SP_SD_CK` | PC12 | 141 | SDMMC1_CK (AF12) | MB2.18 | Spare microSD | Spare |
| `SP_SD_CMD` | PD2 | 144 | SDMMC1_CMD (AF12) | MB2.16 | Spare microSD | Spare |
| `SP_SD_D0` | PC8 | 117 | SDMMC1_D0 (AF12) | MB2.34 | Spare microSD | Spare |
| `SP_SD_D1` | PC9 | 118 | SDMMC1_D1 (AF12) | MB2.32 | Spare microSD | Spare |
| `SP_SD_D2` | PC10 | 139 | SDMMC1_D2 (AF12) | MB2.22 | Spare microSD | Spare |
| `SP_SD_D3` | PC11 | 140 | SDMMC1_D3 (AF12) | MB2.20 | Spare microSD | Spare |
| `SP_SPI3_CS1` | PE11 | 74 | GPIO | MB2.51 | Spare SPI3 chip select | Spare |
| `SP_SPI3_CS2` | PE10 | 73 | GPIO | MB2.55 | Spare SPI3 chip select | Spare |
| `SP_SPI3_CS3` | PE9 | 70 | GPIO | MB2.52 | Spare SPI3 chip select | Spare |
| `SP_T3C1` | PB4 | 162 | TIM3_CH1 (AF2) | MB1.8 | Spare timer | Spare |
| `SP_T3C2` | PB5 | 163 | TIM3_CH2 (AF2) | MB1.10 | Spare timer | Spare |
| `SP_T3C3` | PB0 | 56 | TIM3_CH3 (AF2) | MB1.54 | Spare timer | Spare |
| `SP_T3C4` | PB1 | 57 | TIM3_CH4 (AF2) | MB1.56 | Spare timer | Spare |
| `SP_T4C3` | PD14 | 104 | TIM4_CH3 (AF2) | MB2.42 | Spare timer | Spare |
| `SP_T4C4` | PD15 | 105 | TIM4_CH4 (AF2) | MB2.40 | Spare timer | Spare |
| `SP_U7_RX` | PE7 | 68 | UART7_RX (AF7) | MB2.56 | Spare UART | Spare |
| `SP_U7_TX` | PE8 | 69 | UART7_TX (AF7) | MB2.54 | Spare UART | Spare |
| `SP_U6_CTS` | PG15 | 160 | USART6_CTS (AF7) | MB2.7 | J3 TELEM (spare) | Spare |
| `SP_U6_RTS` | PG8 | 112 | USART6_RTS (AF7) | MB2.31 | J3 TELEM (spare) | Spare |
| `SP_U6_RX` | PG9 | 152 | USART6_RX (AF7) | MB2.15 | J3 TELEM (spare) | Spare |
| `SP_U6_TX` | PG14 | 157 | USART6_TX (AF7) | MB2.11 | J3 TELEM (spare) | Spare |

## MCU pins that stay on the MCU board

| Net | MCU pin | LQFP | Function |
|---|---|---:|---|
| `FLASH_CS` | PI0 | 131 | GPIO |
| `FLASH_SCK` | PI1 | 132 | SPI2_SCK (AF5) |
| `FLASH_MISO` | PI2 | 133 | SPI2_MISO (AF5) |
| `FLASH_MOSI` | PI3 | 134 | SPI2_MOSI (AF5) |
| `HSE_IN` | PH0 | 29 | RCC_OSC_IN |
| `HSE_OUT` | PH1 | 30 | RCC_OSC_OUT |

| Pin | Connection | Source or reason |
|---|---|---|
| `PDR_ON` (171) | 3.3 V. V2 leaves it floating. | Keeps the internal reset supervisor on |
| `BOOT0` (166) | 10 kΩ pulldown on MCU board, button to 3.3 V on sensor board | Enters the ROM bootloader (AN2606 Pattern 10) |
| `NRST` (31) | 100 nF on MCU board, button to ground on sensor board | Same capacitor as V2 |
| `VBAT` (6) | 3.3 V | No backup battery is fitted |
| `VDDA` (39), `VREF+` (38) | `+3V3` through ferrite FB2, with 1 µF + 100 nF at each pin | Analog supply filtering |
| `VDD33USB` (114) | 3.3 V | USB regulator off. LQFP176 has no `VDD50USB` pin |
| `SWDIO`, `SWCLK`, `SWO` | No test pads. The sensor-board RP2040 probe reaches SWD, `NRST` and `BOOT0` through MB1/MB2 | The pad row blocked `NRST` routing between MB1 and the MCU; the MCU board can only be debugged when stacked |

## External flash

**Part:** Winbond W25N01GVZEIG, 1 Gbit (128 MB) 3.3 V SLC NAND, WSON-8 (8 × 6 mm), on SPI2.

- **Why NAND:** flight logs are written once in order, which suits its 2 KB pages and 128 KB blocks. Typical page program is 250 µs and block erase is 2 ms.
- **Capacity:** about 55 minutes at an estimated 40 kB/s (100-byte records at 400 Hz).
- **Why SPI instead of QUADSPI:** logging needs far less bandwidth than one SPI lane provides, and firmware runs from internal flash. QUADSPI pins are either spread across the MCU package or would displace the baro and magnetometer buses. SPI2 on `PI0` to `PI3` sits together on one side.
- **Wiring:** place the part beside MCU pins 131 to 134. Pull `/WP` and `/HOLD` to 3.3 V through 10 kΩ, and fit 100 nF at `VCC`.
- **Do not fit the W25N01GW.** The current firmware header names that part, and it is a 1.8 V device.
- **Log download:** logs come out over the debug UART through the USB-C debug probe. A 10-minute log is about 24 MB, which takes about 80 seconds at the 3 Mbaud target and about 9 minutes at today's 460800 baud.

## 3.3 V regulator

`+5V` feeds a TI `TPS62912RPUR` 2 A, 2.2 MHz synchronous buck on the MCU board.

- **Parts:** `XGL4020-222MEC` inductor, `BLE18PS080SN1D` output ferrite, `BLM15PD121SN1D` VDDA and VREF+ ferrite, 2 × `CL21A106KAYNNNE` (10 µF 25 V X5R) + `0402B222K500NT` input, and 6 × `CL21A226MAQNNNE` (22 µF 25 V X5R) output and post-filter. A 10.7 k / 3.40 k divider sets 3.318 V.
- **X5R output capacitors:** the 25 V rating keeps more capacitance at 3.3 V DC bias than the 10 V X7S parts they replace; X5R loses up to 15 % at 85 °C. Check the effective output capacitance against the TPS62912 datasheet's stable range before layout.
- **Thermal:** at 0.6 A from 5.25 V, the buck loses about 0.22 W and stays at or below a calculated 104 °C junction at 85 °C ambient.
- **Placement:** keep the inductor and switching loop away from the MMC5983.
- **MCU limit (unconfirmed):** U1's maximum supply current at 400 MHz and the LQFP176 thermal resistance come from DS12110, which has not been reviewed. Until then, measure U1's current at the flight clock.

## Core supply

The STM32H743 has no SMPS, so the core always runs from the internal LDO, which is fed from `VDD`.
The design clock is 400 MHz at VOS1, which leaves more thermal margin in the stack than 480 MHz at VOS0.

| Pin | Connection |
|---|---|
| `VDD` (14 pins) | 3.3 V, 100 nF at each pin plus one 4.7 µF |
| `VCAP` (81, 125) | 2.2 µF at each pin, ESR under 100 mΩ (**unconfirmed** against DS12110) |

## ROM bootloader protection

With `BOOT0` high, the bootloader checks FDCAN, USART, I2C, and SPI before USB (AN2606 Figure 80),
so noise or traffic on those pins can stop DFU from starting. DFU itself runs from HSI48 with CRS,
so it does not need the crystal or VBUS sensing.

| Pin | Part | Reason |
|---|---|---|
| `PA4`, `PA15`, `PE11` (`SP_SPI3_CS1`) | 10 kΩ pull-up, MCU board | Deselects bootloader SPI1, SPI3, SPI4 |
| `PI0` (`FLASH_CS`) | 10 kΩ pull-up, MCU board | Keeps flash deselected and deselects bootloader SPI2 |
| `PA8`, `PC9` | 10 kΩ pull-up, MCU board | Holds bootloader I2C3 idle |
| `PA3` (`PWM_SP2`) | 10 kΩ pull-up, MCU board | Holds bootloader USART2 RX idle |
| `PB15` (`DBG_RX`) | 10 kΩ pull-up, MCU board | A low level blocks bootloader interfaces (AN2606 Table 146) |
| `PB6` | 10 kΩ pull-up, MCU board | Holds bootloader I2C1 clock idle |
| `IMU_CS`, `BARO_CS`, `MAG_CS` | 10 kΩ pull-up, sensor board | Keeps sensors off their SPI buses |
| `GPS_SCL`, `GPS_SDA`, `BATT_SCL`, `BATT_SDA` | 2.2 kΩ pull-up, sensor board | I2C idle state |
| `MOTOR1`, `MOTOR2` | 10 kΩ pulldown, power board | Holds ESC inputs low during reset (design choice) |

Bootloader V9.0 can need a second reset after power-on. Versions before V9.1 can also lock the
supply configuration, so power-cycle after using DFU on those parts.

## Battery input surge protection

```text
XT60 (+) --> shunt --+--> ESC power pads
                     +--> bulk capacitors to ground
                     +--> TVS to ground
                     +--> servo and electronics regulators
```

- **No reverse-polarity protection:** a reversed pack can destroy the regulators, ESCs,
  capacitors, TVS, INA226, and the boards they feed. The keyed XT60 is the only safeguard. Check
  new battery leads with a meter, and use a fused smoke stopper for the first power-up of each build.
- **Bulk capacitors:** fit one Panasonic `EEH-ZA1H101P` (100 µF, 50 V hybrid, 28 mΩ) and one
  `EEE-FK1H221GP` (220 µF, 50 V, about 180 mΩ) from the load side of the shunt to ground. The
  hybrid supplies fast current and the higher-ESR capacitor damps ringing. They do not replace
  the input capacitors on the ESCs.
- **TVS:** fit a BORN `5.0SMDJ26A` (5 kW, SMC, JLCPCB C910143) across the battery rail, cathode to the rail
  and anode to ground. Its 26 V standoff suits standard 4.2 V per cell packs, but not 4.35 V per
  cell high-voltage packs.
- **Battery monitor:** a TI `INA226AIDGSR` reads a Yezhan `ASR-M-5-0.5F` (0.5 mΩ, 3920, 9 W at
  70 °C) shunt. The shunt is two-terminal, so its footprint carries net-tied Kelvin taps at the
  inner pad edges; route `SHUNT_P` and `SHUNT_N` from those taps as a pair. INA226 inputs are
  rated 36 V operating and 40 V absolute, the same envelope as the TPS5430s, so the surge limits
  below cover it too. At 0.5 mΩ its ±81.92 mV range is ±164 A with 5 mA resolution.
- **Regulator input capacitors:** use 10 µF, 50 V X7R parts.
- **Simulated surge:** a full 6S pack reaches up to about 45 V at the regulators with ceramics
  alone. With these parts, plug-in peaks at 33.8 V (TVS at 25 °C) to 34.7 V (85 °C), against the
  TPS5430's 36 V operating and 40 V absolute limits. ESC braking at 60 A with the battery connected
  reaches 30.7 V.
- **Battery disconnect during regen:** the rail reaches 35.3 V at 20 A, 36.3 V at 30 A, and 39.0 V
  at 60 A. The TVS is rated for about 6 to 26 J, while two rotors hold an estimated 38 to 128 J, so
  it cannot absorb a full regen stop into a disconnected bus. It typically fails short across the
  battery, and the board has no fuse.
- **ESC path:** no series diode or ideal-diode controller. Motor braking returns current to the
  battery, and blocking it can create a voltage spike that damages the ESCs.

## 5 V regulators

All three TPS5430 regulators use a Bourns `SRP7050TA-150M` inductor (15 µH, 6.0 A saturation, 81 mΩ typical / 92 mΩ max DCR), a Diodes Inc. `B560C-13-F` catch diode (60 V, 5 A), and a 10 k / 3.24 k feedback divider.

- **Inductor loss:** at a full 3 A the copper loss is about 0.8 W per inductor (1.15 W at hot DCR), against 0.27 W for the XAL7070 it replaced, which JLCPCB does not stock. Give each inductor copper area, and measure its temperature at the servo rails' sustained load.

C24 (`+5V_PWR`), C25 (`+5V_SERVO_L`), and C26 (`+5V_SERVO_R`) are do-not-populate 470 pF C0G footprints across each 10 k feedback resistor. With the earlier XAL7070 inductor, the model raised worst-case phase margin to 43.4° on the electronics rail and 46.2° on the servo rails when populated, assuming an ideal VSENSE input. Populate them only if a bench load step shows inadequate damping.

## Servo rail decoupling

Each of the two servo rails (left: S1 and S3, right: S2 and S4) gets:

| Part | Quantity per rail | Placement |
|---|---:|---|
| `10TPE220ML`, 220 µF, 10 V POSCAP | 2 | One at the regulator output, one near the servo headers |
| 10 µF, 50 V X5R ceramic (1206) | 2 | One within a few mm of each servo header |
| 100 nF X7R ceramic | 2 | One directly at each servo header |

- **Why two POSCAPs:** modeling the TPS5430's internal compensation (SLVS632L Equations 7 and 15) with the XAL7070 inductor over component tolerances gives a worst-case phase margin of 28.8° with one POSCAP, 37.2° with two, and 31.3° with three. With the SRP7050TA and two POSCAPs, the same model gives 40.7°.
- **Do not add more bulk capacitance** without rechecking regulator stability.
- **Capacitors do not cover a stall:** 440 µF supplies 1 A above the regulator's limit for only about 110 µs at 0.25 V of sag. Each rail's sustained servo current must stay within the regulator's 3 A rating.

## USB and external port power

- **Power mux:** a `TPS2116DRLR` selects `+5V_PWR` first, then USB VBUS, and outputs `+5V`.
- **Hold-up:** C28, a KEMET `T521V107M016ATE050` (100 µF, 16 V polymer, 50 mΩ), limits switchover droop on `+5V` to about 0.18 V at 1.2 A.
- **External ports:** a `TPS2553DBVR` current-limited switch (544 to 673 mA) feeds `+5V_EXT` to J1 GPS, J2 RC, and J3 TELEM.
- **USB-only load:** about 530 mA with no external devices and 850 mA with the estimated GPS, receiver, and telemetry load. Use a USB-C source rated at least 1.5 A for full bench operation.

## Electronics rail decoupling

The electronics regulator gets two `10TPE220ML` 220 µF, 10 V POSCAPs: one at the regulator output
and one near the `+5V_PWR` pins of PB1.

- **Modeled result:** with the full stack (SRP7050TA, TPS2116 mux, T521V 100 µF hold-up capacitor, and four 10 µF + 100 nF pairs), worst-case phase margin is 41.0°.
- **Do not add more bulk capacitance** to this rail without rechecking regulator stability.

## External connectors

Signal names are from the flight controller's side. Its `TX` connects to the device's `RX`.

**J1 GPS, sensor board, JST-GH 6-pin.** Check your BN-880 cable's order before crimping.

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Net | `+5V_EXT` | `GPS_TX` | `GPS_RX` | `GPS_SCL` | `GPS_SDA` | `GND` |

**J2 RC, sensor board, JST-GH 4-pin.**

| Pin | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Net | `+5V_EXT` | `RC_TX` | `RC_RX` | `GND` |

**J3 TELEM, sensor board, JST-GH 6-pin (spare).**

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Net | `+5V_EXT` | `SP_U6_TX` | `SP_U6_RX` | `SP_U6_CTS` | `SP_U6_RTS` | `GND` |

**J4 USB, sensor board, USB-C.** `VBUS` feeds the power mux and reaches `USB_VBUS` through a 10 kΩ
/ 15 kΩ divider. That keeps `PA9` under 4 V with its internal pull-up active and
limits current if the bootloader drives the pin as USART1 TX (AN2606 Table 146).
`CC1` and `CC2` each get 5.1 kΩ to ground. `D+` and `D-` go to the debug probe by default, with a
0 Ω option to `USB_DP` and `USB_DM` for STM32 DFU.

On the MCU board, `USB_DP` and `USB_DM` are a 90 Ω differential pair: 0.23 mm traces with a 0.15 mm gap, on
F.Cu over the In1 GND plane, with the F.Cu GND pour 0.2 mm away. This only holds for JLCPCB stackup
**JLC04161H-7628** (0.2104 mm prepreg, εr ≈ 4.4), so choose it when ordering. A 2D field solve gives
90.0 Ω, or 92.5 Ω with no coplanar ground. MB2 puts `D+` (28) and `D-` (30) next to each other on the
inner row, so the pair stays coupled for about 7 mm from the MCU right up to the pads, with no split around a pad.

**Servo outputs, power board edge, right-angle 3-pin 2.54 mm (Samtec `TSW-103-08-G-S-RA`).** Pin 1
`GND`, pin 2 servo rail, pin 3 signal. Vertical headers do not fit under the sensor board.

| Output | Signal | Timer | Rail |
|---|---|---|---|
| S1 (left tilt) | `SERVO1` | TIM5_CH1 | Left |
| S2 (right tilt) | `SERVO2` | TIM8_CH1 | Right |
| S3 | `SERVO3` | TIM5_CH2 | Left |
| S4 | `SERVO4` | TIM8_CH2 | Right |

**ESC signals, power board, JST-GH 2-pin.** Pin 1 `GND`, pin 2 signal. ESC1 is `MOTOR1` and ESC2
is `MOTOR2`. Both must stay on one GPIO port because the DShot driver writes them with a single
DMA transfer. `PWM_SP1` and `PWM_SP2` end at test pads on the power board.

## Firmware changes this map requires

- Port the platform layer to the single-core STM32H743 (RM0433): build `flapjack_v3` with `SINGLE_CORE`, use a CM7-only linker script over the 2 MB flash, and run the CM4 tasks on the CM7.
- Add a `flapjack_v3` board target with `PWR_LDO_SUPPLY`.
- `LED_CM7` and `LED_CM4` keep their net names so the sensor board is unchanged. Assign them new meanings in firmware.
- Rework the unused flash driver for the W25N01GV on SPI2 (`PI0` to `PI3`), and add read, block erase, and bad-block handling.
- Raise the debug UART (`USART1`) from 460800 baud to a 3 Mbaud target for log download.
- Move `UART_3` (receiver) to `PD8`/`PD9`. The instance and AF7 stay the same.
- Move the magnetometer from SPI5 to SPI4 on `PE2` (SCK), `PE5` (MISO) and `PE6` (MOSI), all AF5. Its chip select and interrupt stay on `PF4` and `PF3`.
- Enable `USB33DEN` before using native USB.
- Set `HSE_VALUE`, run SYSCLK from the PLL at 400 MHz (VOS1), and set matching flash wait states and bus dividers.
- Add drivers for the INA226 (I2C2 address 0x40, `PF2` alert) and the GPS compass (I2C1). The INA226 has no charge or energy accumulator, so integrate current and power in firmware.
- Replace the BMP390 driver with a BMP581 driver. Bus and pins are unchanged (SPI5, CS `PF6`, INT `PF10`), but the register map differs.
- Add a status LED driver on `PE3` (`LED_CM7`), `PE4` (`LED_CM4`), and `PI9` (`LED_FAULT`). The firmware does not drive LEDs today.
- Enable `SERVO3` and `SERVO4` when the airframe uses them. The firmware drives two servos today.

## Open items

1. **Stack dry-fit.** On the first assembled boards, measure both connector mated heights and confirm the standoffs, JST-GH connectors, and bulk capacitors fit as budgeted.
2. **Plug-in surge measurement.** On the built board, scope the regulator rail while connecting a full pack. It should stay below 36 V.
3. **BN-880 cable pin order.** Check it against J1 GPS.
4. **Debug UART speed.** Confirm on the bench that the RP2040 debug probe sustains 3 Mbaud without dropping data, and lower the target if it does not.
5. **Servo rail measurement.** Measure servo stall current, then scope each rail during servo starts, reversals, and a load step.
6. **5 V regulator damping.** Load-step all three rails. Populate C24 to C26 only if damping is inadequate.
7. **3.3 V and MCU thermal.** Measure buck ripple, buck temperature, and U1 supply current at the flight clock.
8. **STM32H743 datasheet review.** Confirm the VCAP capacitors, VDD decoupling, HSE crystal margin, supply current, and thermal limits against DS12110 and RM0433.
9. **5 V inductor temperature.** Measure the SRP7050TA temperature at each rail's sustained load.
