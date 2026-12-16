# Flapjack V4: power board plan

**Status: schematic review done 2026-12-15 ([`power_review.md`](power_review.md)); layout next.** The V3 power board was never laid out or built,
so V4 lays it out for the first time. The schematics are in [`power_brd/`](power_brd/).

The V4 FC plan ([`plan.md`](plan.md)) assumed "the V3 power board is reused unchanged". The V3 power
board exists only as schematics, so the FC's mechanics now define the power board, not the other way
round.

## Requirements (decided 2026-12-15)

- **Servos:** 4 outputs, S1 to S4, as in V3: right-angle 2.54 mm headers, two outputs on each of two
  3 A TPS5430 rails; normally one servo per rail (2026-12-16). `SERVO5`/`SERVO6` end at test pads TP1/TP2. `SERVO7`/`SERVO8` (PB1 pins 22/24)
  are unused.
- **Motors:** 2 ESCs, JST-GH signal connectors and solder pads for ESC battery leads, as in V3.
- **Battery:** standard LiPo, 2S to 6S (up to 25.2 V). V3's 26 V standoff TVS and the TPS5430s
  (36 V maximum) stay. 4.35 V/cell HV packs are out of scope.
- **Build:** 4-layer, JLCPCB assembles the SMD parts on the top side, like the FC. JLC also places PB1
  (decided 2026-12-16). XT60, servo headers and the ESC solder pads are hand-soldered, as in V3.

## Changes from the V3 schematics

| Change | Why |
|---|---|
| PB1 pins 22 and 24 no longer go to GND; both are no-connect | The V4 FC carries `SERVO7`/`SERVO8` on them. A driven output into GND only stays safe because of R141/R142 on the FC |
| `PWM_SP1`/`PWM_SP2` renamed `SERVO5`/`SERVO6` (nets and TP values) | Match the FC's net names |
| R14/R15 MOTOR pulldowns 10 kΩ → 220 kΩ; new 220 kΩ R16–R19 on SERVO1–4_OUT | Review P1, P4 |
| D5/D6 SMAJ6.5A on the servo rails | Review P11; 6.5A since the rails went to 6 V |
| R3 3.24 kΩ → 3.3 kΩ (4.92 V electronics rail) | Review P15 |
| Servo rails 6.01 V: R5/R7 2.55 kΩ, nets `+6V_SERVO_L`/`R` | More servo torque and speed; see the "6 V servo rails" section of `power_review.md` |
| R8–R11 servo series 270 Ω → 330 Ω | Keeps a signal shorted to the 6 V rail under the MCU pin's 20 mA |
| C2/C3 → 8 × 9 mm polymer and 6.3 × 7.7 mm electrolytic, 100 µF 50 V each | Review P17 |
| `BATT_RTN` net joined to `GND` by net tie NT1 | Review P18 |
| TP3–TP7 on the rails and GND | Review P19 |
| H1–H4 unplated, no net | Review P20 |
| ESC1/ESC2 assembled by JLC; buck input caps two 1206 per buck (C27–C29 added) | Review P23, P24 |

Everything else is V3 as committed in `819ef1e` (JLCPCB-stock parts and LCSC fields).

## Interface to the FC (PB1)

PB1 is `TFM-115-32-L-D-A` on the power board, mating with the FC's `SFM-115-02-L-D-A`. Mated height is
11.81 mm, which sets the 12 mm M3 standoffs.

| Pins | Net | Notes |
|---|---|---|
| 1, 3, 5 | `+5V_PWR` | Electronics rail to the FC's TPS2116 mux |
| 29 | `+3V3` | From the FC; powers the INA226 |
| 9, 11, 13 | `BATT_SDA`, `BATT_SCL`, `BATT_ALERT` | INA226 at 0x40 on the FC's I2C2 (the FC has the 2.2 kΩ pull-ups) |
| 4, 6, 15, 17 | `SERVO1` to `SERVO4` | 330 Ω series and 220 kΩ pulldown on the power board |
| 8, 19 | `MOTOR1`, `MOTOR2` | 270 Ω series and 220 kΩ pulldown on the power board |
| 16, 18 | `SERVO5`, `SERVO6` | Test pads only |
| 22, 24 | `SERVO7`, `SERVO8` on the FC | No-connect here |
| all others | `GND` | |

## Mechanics

The FC defines these. Coordinates are the FC board's, viewed from the top, and the power board uses
the same frame:
- **Outline:** 70.1 × 70.1 mm, (90.45, 93.45) to (160.55, 163.55).
- **M3 holes:** H1 (96.8, 96.8), H2 (157.2, 96.8), H3 (96.8, 157.2), H4 (157.2, 157.2).
- **PB1:** centred at (127.0, 158.0). Pin 1 is at (135.89, 156.635), pin 2 at (135.89, 159.365), and
  pin 29 at (118.11, 156.635). The power board's TFM pin 1 must land under the FC's SFM pin 1, so
  the TFM footprint is placed at (127.0, 158.0) **rotated 180°** (pin 1 at (135.89, 156.285)).
- **Height:** power-board top-side parts must stay under the FC's underside. That leaves 11.81 mm
  minus the parts on the FC's underside (only PB1).
- **FC overhangs:** J4 USB-C sits on the FC's right edge at y = 131.5 and overhangs it by about 1 mm.
  It must stay reachable with the stack assembled.

## Next steps

1. Lay out the board ([`power_review.md`](power_review.md) section A's [L] items).
2. Review the layout and production files with review agents, as for the FC, and fix the findings.
