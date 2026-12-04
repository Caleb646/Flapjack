# V3 sensor board: placement

The sensor board sits on top of the stack. The MCU board plugs into its underside,
and the power board sits 12 mm below on M3 standoffs.

## Coordinates

All positions are in **MCU-board coordinates**: mm from the MCU board's top-left
corner, +x right, +y down, seen from above (sensor board top). The sensor `.kicad_pcb`
uses the same absolute KiCad coordinates as `mcu_brd.kicad_pcb`, with the MCU origin
at KiCad (100, 100). Subtract 100 from KiCad coordinates to get the values below.

## Outline

- Rounded rectangle, x −6.5 … 60.5, y −6.5 … 61.5 (67 × 68 mm), corner radius 2 mm.
- 2-layer, 1.6 mm. It covers the 54 × 54 mm MCU board, PB1 along the bottom edge,
  and the four M3 holes.

## Holes

| Ref | Size | Position (MCU coords) | Mates with |
|---|---|---|---|
| H1 | M3 | (−3.2, −3.2) | power board, 12 mm standoff |
| H2 | M3 | (57.2, −3.2) | power board, 12 mm standoff |
| H3 | M3 | (−3.2, 57.2) | power board, 12 mm standoff |
| H4 | M3 | (57.2, 57.2) | power board, 12 mm standoff |
| H5 | M2 | (3.5, 3.0) | MCU board H5 (per pinmap.md) |
| H6 | M2 | (48.0, 51.0) | MCU board H6 (per pinmap.md) |

## Inter-board connectors (all on B.Cu, sensor-board underside)

| Ref | Part | Centre | Mates with |
|---|---|---|---|
| MB1 | SFM-130-02-L-D-A | (4.5, 27.0) | MCU board left TFM-130 header |
| MB2 | SFM-130-02-L-D-A | (49.5, 27.0) | MCU board right TFM-130 header |
| PB1 | SFM-115-02-L-D-A | (27.0, 58.0) | power board TFM-115 header |

- MB1/MB2: all 60 pins were checked numerically against `mcu_brd.kicad_pcb`. Each pin
  lands on its MCU header pin with the same net. The alignment NPTHs (1.42 mm) at
  y 6.995 and 47.005 match.
- **PB1 orientation, which the power board must follow:** the long axis runs along x,
  pitch 1.27 mm. Pin 1 (+5V_PWR) is at the **right** end, (35.89, 56.635). Odd pins
  are on the row nearer the MCU board (y 56.635) and run leftwards to pin 29 (+3V3)
  at (18.11, 56.635). Even pins are on the outer row (y 59.365). The alignment
  NPTHs are at (16.52, 58.0) and (37.48, 58.0). The power board's TFM-115 must have
  pin 1 directly below (35.89, 56.635) as seen from above.
- PB1 pinout: 1/3/5 +5V_PWR, 29 +3V3, 4/6/15/17 SERVO1–4, 8/19 MOTOR1–2,
  16/18 PWM_SP1–2, 9/11/13 BATT_SDA/SCL/ALERT, all other pins GND.

## Sensor-board connectors and user parts (top side)

| Ref | Function | Position (MCU coords) | Edge / facing |
|---|---|---|---|
| J1 | GPS (JST-GH 6) | (36.0, −3.45), rot 180 | top edge, opens up (−y) |
| J3 | SP_U6 serial (JST-GH 6) | (57.45, 8.5), rot 90 | right edge, opens right |
| J2 | RC receiver (JST-GH 4) | (57.45, 21.3), rot 90 | right edge, opens right |
| J4 | USB-C (GCT USB4105) | (57.4, 31.5), rot 90 | right edge, opens right |
| SW2 / SW3 | BOOT0 / RESET | (−3.4, 10.5) / (−3.4, 17.5) | left edge |
| D1–D3 | status LEDs | x −3.8, y 23.3 / 26.5 / 29.7 | left edge |
| D4–D6 | status LEDs | y 60.2, x 6 / 9.5 / 13 | bottom edge |
| SW1 | RP2040 BOOTSEL | (22.0, 59.3) | bottom edge |

- U3 MMC5983MA magnetometer is at (10.0, −2.4), the top-left corner.
- U1 BMI323 IMU is at (26.0, 27.0), the stack centre.
- The RP2040 debug probe is at U6 (38, 39), with its flash at U7 (33, 28) and Y1
  at (34.6, 47.8). USB protection is U5 at (44.6, 31.5).

## Constraints the power board must follow

1. Put the TFM-115 at centre (27.0, 58.0), with pin 1 at the right end and the odd
   row toward the MCU board, as described above.
2. The four M3 holes must sit at the H1–H4 positions with 12 mm standoffs. The
   power-board outline must contain them and the TFM-115.
3. Keep battery and ESC high-current loops, and any inductor, away from the top-left
   quadrant (x < 20, y < 15). U3 is the magnetometer and is very sensitive to DC
   current loops and stray fields.
4. With 12 mm standoffs, parts on the power board's top side that sit under the
   MCU-board footprint (x 0 … 54, y 0 … 54) share the space below the MCU board.
   Check the MCU board's bottom-side heights before placing tall parts there.
5. PB1 carries +5V_PWR on pins 1/3/5, which feeds the TPS2116 (U4) input beside VBUS,
   and +3V3 on pin 29. GND is on every remaining pin, so there is plenty of return
   path.

## USB routing (for reference)

- CONN_DP/DM are routed J4 → U5 (USBLC6) → R13/R14 → R25/R26 → RP2040 pins 46/47 on
  F.Cu over the B.Cu ground pour, with coplanar F.Cu ground beside them.
- Geometry: trace width 0.30 mm, gap 0.15 mm, ground clearance 0.15 mm. The
  ground clearance comes from the GND pours' own 0.15 mm zone clearance, not from
  the USB net class, which is 0.13 mm for other signals. On 1.6 mm FR-4 (εr 4.5, 15 µm mask), a finite-difference field solver gives
  Zdiff ≈ 89 Ω (90.5 Ω at εr 4.3). Checked against Hammerstad-Jensen and
  Ghione-Naldi to within about 1 %.
- The pair is coupled only on the J4→U5 run (~7 mm) and the R25/R26→RP2040 fan-in
  (~2 mm, 0.25 mm traces at 0.4 mm pitch). Elsewhere the U5 and 0402 pads split it.
  This is fine for full-speed USB at 12 Mbps.
- The DNP pull-up stubs R15/R16 are about 1 mm.
