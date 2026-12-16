# Flapjack V4: power board review

The power board gets the same review as the FC ([`production_review.md`](production_review.md)).
Four review agents read the schematics on 2026-12-15: power stage, FC interface and firmware, parts
and BOM, and mechanics and layout readiness. The layout review follows in section B.

Status marks: **[✓]** fixed or accepted, **[L]** handled in the layout, **[?]** a question for the
user, collected at the end.

## A. Schematic review

### Interface to the FC

- **P1. [✓] The 10 kΩ MOTOR1/MOTOR2 pulldowns (R14/R15) break the BLHeli_S boot settings write.**
  - `blheli_boot.c` idles the line high with the STM32's 30–50 kΩ internal pull-up, so a 10 kΩ
    pulldown holds it near 0.7 V, a logic low.
  - **Fix:** R14/R15 are 220 kΩ (C22961, Basic). The line still idles near 2.7–2.9 V, and it still
    pulls low when the FC is off. Check the settings write on the bench with the first board.
- **P2. [✓] The back-feed rule in FC item 46 was wrong on two counts.**
  - The power board has 270 Ω (R8–R13) in series with S1–S4 and MOTOR1/2, so back-feed is at most
    about 10 mA, not "tens of milliamps".
  - The INA226 runs from the FC's +3V3 (PB1 pin 29), so it answers on USB alone. The gate is now
    "bus voltage above 5.5 V", re-checked continuously. Item 46 and the `plan.md` rule are corrected.
- **P3. [✓] The INA226 settings weren't written down anywhere.** Added to `plan.md`'s firmware list:
  - address 0x40;
  - CONFIG and CALIBRATION (0x0800, 5 mA LSB, ±164 A) re-written every power-up;
  - signed current;
  - `BATT_ALERT` on PF2 with the FC's 10 kΩ pull-up;
  - a 5.5 V bus-under-voltage alert;
  - a bench trim factor.
- **P4. [✓] Servos twitch at boot.** Their inputs float until the FC drives them.
  - **Fix:** 220 kΩ pulldowns R16–R19 on SERVO1–4_OUT, the same part as P1.
- **P5. [✓] PB1 pin-out and mating.** Checked:
  - All 30 nets match the FC's SFM pin for pin. Pins 22/24 are no-connect (`SERVO7`/`SERVO8` on the FC).
  - Contact current is 0.57–0.83 A per pin on +5V_PWR and GND, against a 3.7 A rating.
  - **Orientation:** the TFM must sit at (127, 158) rotated 180°. Its pin 1 then lands at
    (135.89, 156.285), under the FC's SFM pin 1 at (135.89, 156.635). The 0.35 mm y offset is the
    TFM's own pin-row pitch (3.43 mm vs the SFM's 2.73 mm), and both rows share the same centre line.
    At 0°, +5V_PWR would land on the FC's GND pins.
  - The off-centre PB1 position stops the board from being assembled rotated.
- **P6. [?] ESC signal lead pin-out.** ESC1/ESC2 are JST-GH 2-pin with pin 1 GND and pin 2 signal.
  The layout adds G/S silk. The harness needs to match.
- **P7. [✓] Checked and fine:**
  - DShot through 270 Ω;
  - I2C level and pull-ups (the FC's 2.2 kΩ);
  - the INA226's absolute maximums with VS = 0.

### Power stage

All three TPS5430 designs match SLVS632L. Nothing here blocked the build.

- **P8. [L] The high-current path.** The path is XT60 → shunt → ESC pads, up to 60 A.
  - Keep it short. Use copper on all four layers, with via farms of 40+ × 0.3 mm where it changes
    layer.
  - Leave the ESC pads unmasked.
  - Price 2 oz outer copper (question at the end).
- **P9. [L] Heat.**
  - Each TPS5430 dissipates about 1.4 W at 3 A from 25 V. The board's worst case is about 10 W.
  - Spread the bucks at least 15 mm apart, and keep them away from the FC's BMI323 at (121, 145).
  - Use thermal vias under each PowerPAD.
- **P10. [L] The TPS5430 PowerPAD vias are open on both sides.** Paste wicks through them. Tent them
  on the bottom.
- **P11. [✓] Servo regen can lift the servo rails.** A TPS5430 can't sink current.
  - **Fix:** a TVS on each servo rail, D5/D6 SMAJ6.0A (C152112). 6 V standoff, so the leakage at 5 V
    is negligible.
  - SMAJ5.0A was rejected: its 5 V standoff sits at the rail voltage, so it would leak.
- **P12. [?] Servo stall current against the 3 A limit.** Two servos share each rail, and the TPS5430
  limits at 4–6 A. A double stall trips the limit and the rail droops. The decision depends on the
  servo models.
- **P13. [?] There is no fuse and no reverse-polarity protection.**
  - A reversed XT60 destroys the TVS and the bucks.
  - The TVS clamps at 42 V at 119 A, but regen into a disconnected bus can still exceed that.
  - Both are risks to accept or fix.
- **P14. [✓] Accepted with no change:**
  - dropout at the 2S minimum and 3 A;
  - the B560C's forward drop against the PH pin's −0.6 V limit;
  - no RC filter on the INA226 inputs. A series resistor times the 10 µA bias current would add an
    offset.
- **P15. [✓] Feedback divider.** R3/R5/R7 are 3.3 kΩ (C26010, Basic) instead of 3.24 kΩ (Extended).
  The rails come out at 1.221 × (1 + 10/3.3) = 4.92 V, inside the servos' and the FC's input range.
  This saves an Extended-part fee.
- **P16. [?] Stale V3 schematic notes.** Three notes are out of date:
  - "Pull-ups are on the sensor board";
  - "keep it outside the MCU board outline";
  - "Net names follow Design/V3/pinmap.md".

  The kicad MCP has no tool to edit schematic text, so fixing them needs a one-off edit (question at
  the end).

### Mechanics

- **P17. [✓] C2/C3 were 10.5 mm tall.** That left 1.31 mm under the FC, inside the 2 mm keep-out.
  - **Fix:** C2 is now a 100 µF 50 V polymer, 8 × 9 mm (C19100601). C3 is now a 100 µF 50 V
    electrolytic, 6.3 × 7.7 mm (C47023117).
  - Bulk is 200 µF, down from 320 µF. The ESCs carry their own bulk. The polymer's low ESR takes the
    ripple, and the electrolytic's ESR damps the input.
- **P18. [✓] Battery return.** Battery return now has its own net, `BATT_RTN`, carrying the
  high-current return. It connects:
  - XT60 −;
  - the ESC − pads;
  - C2/C3;
  - D1.

  It joins `GND` at one point, net tie NT1, beside the XT60. So the logic ground doesn't share the
  60 A return copper.
- **P19. [✓] Test points.** Added TP3–TP7 for +BATT, +5V_PWR, +5V_SERVO_L, +5V_SERVO_R and GND.
- **P20. [✓] Mounting holes.** H1–H4 were plated pads on GND. They are now plain NPTH M3 holes,
  matching the FC, so the standoffs don't carry ground between boards.
- **P21. [L] Placement.** The plan below fits in about 55 % of the area:
  - XT60 on the right edge between H2 and the FC's USB-C;
  - the input stage near it;
  - the +5V_PWR buck near PB1 pins 1/3/5;
  - one servo buck and its headers on the left, the other on the bottom;
  - nothing tall under the FC's USB-C.
- **P22. [?] Which edge faces forward in the airframe.** This sets where the XT60 and servo headers
  should exit. The layout assumes the FC's frame.

### Parts and BOM

- **P23. [✓] JLC places ESC1/ESC2** (`SM02B-GHS-TB`, C189893, 20k in stock). There was no reason to
  hand-solder them.
- **P24. [✓] Input caps.**
  - Each buck's 10 µF 1210 X7R (C138687, Extended) is replaced by two 10 µF 1206 X5R (C13585, Basic):
    C4/C27, C8/C28, C12/C29.
  - The pair keeps more capacitance under 25 V bias than the single 1210, and it is a Basic part.
- **P25. [✓] J1 (XT60) fields.** The stale SnapEDA fields are removed, and the LCSC field C98732 is
  added. It stays hand-soldered.
- **P26. [L] Footprint and BOM details.**
  - The TPS5430 footprint has a stray "Designator866" silk text.
  - J1's footprint has no through-hole attribute.
  - The DNP C24–C26 still carry LCSC numbers. The BOM script excludes DNP.
- **P27. [✓] Live stock (2026-12-15).** Every assembled part is in stock. The tightest is the
  SRP7050TA inductor (C2045384), 787 in stock against 15 needed. Order the Standard service: the
  electrolytics' reflow limits aren't given for Economic.
- **P28. [?] PB1 by JLC or by hand.** JLC stocks the TFM (C17413469, 21 in stock, $9.58). The FC's
  SFM was hand-soldered (FC item 22). The plan keeps both hand-soldered and leaves PB1 out of the
  CPL.
