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
- **P12. [✓] Servo stall current against the 3 A limit.** Accepted 2026-12-16: normally one servo
  runs on each rail, so a single stall stays inside the 3 A rating and L2/L3's 3.5 A. The note below
  applies only if both outputs on a rail are used. Two servos share each rail, and the TPS5430
  limits at 4–6 A. A double stall trips the limit and the rail droops. The decision depends on the
  servo models. The SRP7050TA-150M is rated 3.5 A rms (6 A sat), so a held 4–6 A double stall
  also runs L2/L3 at about twice their rated heating; if double stalls are expected, move to a
  6.5 A+ rms 15 µH part on the same footprint as well.
- **P13. [✓] There is no fuse and no reverse-polarity protection.** Accepted 2026-12-16: neither is
  wanted.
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
- **P16. [✓] Stale V3 schematic notes.** Fixed by a one-off text edit (approved 2026-12-16, since the
  kicad MCP has no tool to edit schematic text), together with the notes R5 below lists:
  - pull-ups now "on the FC"; the SRP7050TA note now says it sits inside the 11.8 mm stack gap;
  - net names and the PB1 pin assignment now point at `Design/V4/power_plan.md`; "sensor board" and
    "MCU board" read "FC board";
  - every sheet's title block now says V4.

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
- **P22. [✓] Which edge faces forward in the airframe.** Decided 2026-12-16: the edge opposite PB1
  (the ESC edge, top in the layout) faces forward. That matches the FC, whose BMI323 +X arrow
  points the same way; the ESC plugs and battery pads exit forward and the servo headers left. This sets where the XT60 and servo headers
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
- **P28. [✓] PB1 by JLC or by hand.** Decided 2026-12-16: JLC places PB1. The schematic has
  LCSC C17413469, PB1 is back in the position file at 180°, and the BOM is 21 lines, 61 parts. JLC
  has no EasyEDA footprint for it to check against; its alignment pins and pads are symmetric, so
  0° and 180° fit the same, and only the long axis (left-right) matters in the preview. Stock was
  21 on 2026-12-16; check before ordering. Original note: JLC stocks the TFM (C17413469, 21 in stock, $9.58). The FC's
  SFM was hand-soldered (FC item 22). The plan keeps both hand-soldered and leaves PB1 out of the
  CPL.

## B. Layout review

Three review agents read the finished layout on 2026-12-15: FC interface and stack mechanics,
current paths and the bucks, and fabrication, assembly and silkscreen. Each worked on a scratch copy
with R1 updated from the library.

Status marks as in section A, plus **[F]**: a footprint-library fix that is built and tested on a
scratch copy, waiting for the board update (question at the end).

### Section A's layout items

- **P8 (high-current path).** The narrowest necks, worked out with a 0.1 mm finite-difference solve
  over all four layers. Copper is 1 oz outer and 0.5 oz inner; current is 60 A burst and 40 A
  continuous:

  | Net | Neck | Current at 60 A | Rise, 60 A / 40 A | Drop at 60 A |
  |---|---|---|---|---|
  | BATT_IN | F.Cu, 7.1 mm wide, 0.64 mm long, XT60 to R1 | 60 A | heat-sunk by both terminals | 3.0 mV |
  | +BATT | B.Cu, 6.6 mm, between J2 and J4 | 12.4 A | 19 °C / 7.5 °C | 8.4 mV |
  | BATT_RTN | B.Cu, 8.1 mm, at x ≈ 140 | about 24 A | about 60 °C / 24 °C (IPC-2221; about 3 mm long and heat-sunk by J1, so lower in practice) | 8.7 mV |

  Total copper loss is about 1.1 W at 60 A, against 1.8 W in the shunt. 1 oz outer copper is
  enough.
- **P9 (heat).** The bucks are 18 mm or more apart, and each PowerPAD is solid to GND through
  8 vias.
- **P10 (PowerPAD vias).** **[✓]** Not fixed in section A. See L3.
- **P21 (placement).** Done as planned.
- **P26 (footprint details).** **[✓]** The "Designator866" text is fixed in L4. J1 is now marked
  through-hole.

### Findings

- **L1. [✓] The saved board had every zone unfilled.**
  - DRC with `--refill-zones` hid it. A plain plot would have had no pours.
  - **Fix:** the production step refills, saves, and then plots.
- **L2. [✓] Buck hot loops.**
  - The input caps sit 2–3 mm from VIN and pin 6.
  - The catch-diode anode sits 7.6–7.9 mm from Cin−, and returned through one spoked GND via. The
    loop is about 25 mm².
  - The output-cap GND pads had no via within 2 mm.
  - At U2, four +BATT vias cut In1 GND under the loop to 0.4 mm webs.
  - **Fix:**
    - D2, D3, D4, C6, C7, C10, C11, C14 and C15 GND pads are now solid to the pours, through a
      `.kicad_dru` rule. The SMC anode is also the diode's heat path, about 1.2 W.
    - Added GND vias: D2 to 6, D3 to 4, D4 to 3, and one more each by C4, C12/C29 and C8/C28.
    - Removed the two middle +BATT vias at U2. Two are left, about 1.2 A each at 2S.
    - The output-cap vias stay at 1–2 per pad. The space beside the pads carries the vertical
      SERVO3/4/5/6, +3V3 and BATT_ALERT runs.
  - Rotating the diodes to shorten the loop was not done; the vias and solid ties cover most of it.
- **L3. [✓] The PowerPAD thermal vias are open on both sides** (P10).
  - Four of the eight sit inside the paste window, so up to about 40 % of the joint's solder could
    wick to B.Cu.
  - **Fix:** in `TPS5430DDAR.kicad_mod`:
    - the via pads drop their mask layers, so they are tented on the bottom and opened on top only
      by the PowerPAD's own mask window;
    - the pads go from 0.5 to 0.55 mm, which gives a 0.17 mm ring against JLC's 0.15 mm.
- **L4. [✓] The TPS5430 footprint.** The stray "Designator866" prints on all three bucks. The
  footprint also has no courtyard, so courtyard DRC skipped U2–U4, and pin 1 is marked only by a
  longer silk line.
  - **Fix:**
    - delete the text;
    - add a courtyard at ±3.5 × ±2.75 mm (C8/C12 sit 0.005 mm clear of it);
    - add a filled pin-1 dot.
- **L5. [✓] NT1 carried all the buck input return** (about 7 A on 2S) through two vias per side,
  with spokes.
  - **Fix:** NT1 is now solid to its pours.
    - Pad 1 (BATT_RTN) has four in-pad vias. It has no F.Cu BATT_RTN around it, so they must sit in
      the pad.
    - Pad 2 (GND) has six vias.
- **L6. [✓] +BATT via column at x = 130** carried about 3 A per via at 60 A. Added two vias below R1
  pad 4.
- **L7. [✓] Mounting-hole keep-out.** An M3 washer (r 3.5) overlapped the r 3.3 pour clearance. At
  H2 a worn standoff could join BATT_RTN to the FC's GND.
  - **Fix:** the pour keep-out is now r 3.8.
  - The FC keeps r 3.3; it only has GND there.
- **L8. [✓] XT60 polarity was effectively unmarked.** The footprint's "+" falls inside R1 pad 1 and
  is clipped off. Added a 1.5 mm "+" below the body by pin 1.
- **L9. [✓] Hand-soldered parts were in the position file.** J1, S1–S4 and PB1 are now excluded.
  J1 and S1–S4 are marked through-hole.
- **L10. [✓] Tombstoning.**
  - The bootstrap caps' PH pads were solid in the switch-node pour. They now have thermal relief,
    with one 0.3 mm spoke.
  - The 0402 decoupling caps C1, C17, C19, C21 and C23 now have 0.25 mm spokes.
- **L11. [✓] Silkscreen.**
  - Moved 73 designators beside their parts and hid 6 that have no free silk beside them: C21, C28,
    C29, TP5, TP6, and J2–J5's references (their values print instead).
  - Added labels:
    - servo pins S/+/−;
    - ESC GH pins G/S;
    - "ESC1 BAT+" etc. on the bottom ESC pads (the values, so KiCad mirrors them);
    - "FLAPJACK PWR V4" and the date.
  - Left as is, all from library outlines:
    - the overhanging S1–S4/J1 outlines past the edge;
    - C6/C10/C14 outline ends on the L pads;
    - C2/C3 outline touch.

    Gerbers subtract mask from silk.
  - The servo and ESC labels are 0.8 mm tall, as on the FC. There's no room for 1.0 mm.
- **L12. [✓] Plot settings** have drill marks on and mask subtraction off. Production exports pass
  explicit options instead of the board's plot settings.
- **L13. [✓] Checked and fine:**
  - PB1 against the FC's PB1: pin-for-pin net match, pin 1, chirality, NPTH alignment pins.
  - Outlines and holes coincide.
  - Mated height is 11.81 mm. The tallest top part, C2, clears the FC by 2.8 mm.
  - Every connector is reachable with the stack assembled.
  - +5V_PWR carries about 1 A per TFM pin against a 3.7 A rating.
  - Servo trunks drop 25 mV at 3 A.
  - FB dividers are within 2.5 mm of FB and 0.9 mm or more from PH copper.
  - In1 GND is continuous under the bucks.
  - 25 V nets have 0.2 mm or more clearance; copper-to-edge is 0.5 mm.
  - All rules are within JLC's 4-layer limits.
  - LCSC fields match on all 85 symbols.
  - The bottom side has paste-free wire pads only.
- **L14. [✓] Accepted:**
  - The Kelvin pair runs 2.9 mm apart (16 mm² loop). The INA226's averaging hides it.
  - PH copper is about 52 mm² per buck, forced by the pin-out.
  - Some servo and motor signals cross the battery planes, which is fine behind 270 Ω.
  - D1's two +BATT vias are enough for a TVS.
  - ESC2's wires leave past ESC1's joints or past J1.
  - The XT60 and J2–J5 sit in heavy copper, so use an 80 W iron.
  - There are no 3D models for J1, PB1, L1–L3, U2–U4, R1 or the 220 µF caps.
- **L15. [?] The ESC GH ground pin parallels the ESC's battery lead.**
  - Each ESC's signal ground is its BAT−. GH pin 1 on logic GND makes a second
    BATT_RTN-to-GND path beside NT1, carrying about 0.5 A per ESC at 60 A through a GH contact.
  - Options:
    - wire the ESC harness signal-only;
    - or accept it.
  - The board stays as is; this goes with P6.
- **L16. [✓] PB1 is hard to hand-solder.** Moot: JLC places PB1 (P28). Only 0.27 mm of pad shows past the body, and C14's 1.9 mm
  body is 0.97 mm from the north row. That strengthens P28's case for JLC placing PB1.

### Re-review

One agent re-reviewed the layout on a scratch copy with the [F] footprints applied:
- DRC: 0 errors, 0 unconnected, 0 parity.
- No lib-mismatch, courtyard, starved-thermal or isolated-copper items.
- Every [✓] and [F] item above was measured as fixed.
- In1 GND and In2 +BATT are each one region.

- **L17. [✓] The first L5 BATT_RTN via missed NT1.** It sat 0.5 mm off pad 1 with no F.Cu between,
  so it only stitched In1 to B.Cu.
  - **Fix:** replaced it with two vias inside the pad, at (140.4, 116.4) and (140.4, 117.6).
- **L18. [✓] PB1's pads get paste although nobody places PB1.** Moot: JLC places PB1 (P28). The stencil prints all 30 pads, and
  reflow leaves bumps that make L16's hand-soldering harder. Goes with P28:
  - have JLC place PB1;
  - or ask JLC to leave PB1 out of the stencil.

### Board update (2026-12-16)

The fixed `TPS5430DDAR.kicad_mod` is in `Flapjack_Power.pretty`, and R1 and U2–U4 on the board were
replaced from the library (one-off pcbnew python, approved). Zones are refilled and saved.
- DRC: 0 errors, 0 unconnected, 0 parity. The 26 warnings left are library silk on pads and edges.
  Since 2026-12-16 three named rules in `power_brd.kicad_dru` set those exact cases to ignore
  (connector silk past the edge, polarity marks on J1/C6/C10/C14's neighbours' pads, the C2/C3
  outlines), so DRC shows 0 warnings. Gerbers are unchanged.
- Production files are in `power_brd/jlcpcb/` (not committed): gerbers with separate PTH/NPTH drills,
  `power_brd_bom.csv` (18 lines, 60 parts) and `power_brd_cpl.csv`. They match the re-reviewed
  scratch copy apart from aperture numbering and the C6/C7 labels.
- Test points now carry their net on the silkscreen in place of the TPn designator: VBAT (TP3),
  5V (TP4, the FC supply), GND (TP7), 5V S1/3 (TP5) and 5V S2/4 (TP6) for the two servo rails, and
  S5/S6 (TP1/TP2) for the spare FC servo outputs. D5/D6's designators moved right of the diodes to
  make room.

### 6 V servo rails (2026-12-16)

The servo rails move from 4.92 V to a fixed 6.01 V for the extra servo torque and speed.
- R5/R7 3.3k → 2.55k (C2933383, extended): Vout = 1.221 × (1 + 10k/2.55k). R4/R6 stay 10k as the
  TPS5430 compensation expects.
- D5/D6 SMAJ6.0A → SMAJ6.5A (C169450): a 6.0 V standoff part leaks at the 6.23 V worst-case rail (Vref 1.196–1.245 V over
  temperature, 1 % resistors); the
  6.5A breaks down at 7.2 V minimum.
- R8–R11 270 → 330 Ω: a servo signal shorted to the 6 V rail stays at 19.1 mA worst case, under the MCU pin's
  20 mA. R12/R13 stay 270 Ω because the ESC plugs carry no rail. With the pin high-impedance, a
  short still puts 6 V on a 5.5 V-rated pin; accepted as a wiring-fault case.
- Nets renamed to +6V_SERVO_L/R. The six rail zones were moved to the new nets with a one-off
  pcbnew script (approved); the MCP has no zone-net edit.
- Silkscreen: "SERVO 6V" above S1, and the rail test points read "6V S1/3" and "6V S2/4".
- Unchanged: L2/L3, D3/D4 and the 10 V output caps (60 % of rating).
- The rail needs 7.3 V in at 1 A and 8.0 V at 3 A, so on 2S it runs about 5.3–5.9 V for most of
  the pack; 6 V is only guaranteed from 3S. A servo rated 4.8–6.0 V can see 6.2 V. Servo current rises about 20 %,
  which makes P12 slightly worse.
- DRC: 0 errors, 0 unconnected, 0 parity. ERC: 0. BOM is now 20 lines, 60 parts.

### Review pass 3 (2026-12-16)

Three agents (circuit, layout, fab + FC mate) re-reviewed the board after the 6 V change. No blockers.
- **R1. [✓] Input-cap GND ends were spoked** while their +BATT ends sat solid (C4/C27/C8/C28/C12/C29,
  25–34 % ring coverage). Added to the "buck loop grounds solid" rule; now 94–100 %.
- **R2. [✓] Silkscreen nudges.** S1/S3/S2 designators sat nearer the next header down; moved up
  0.3 mm. R7's ran under L2 and C22's inside H3's washer; moved 0.3 mm clear. C20's nudged off S3's
  "S" label. Date now 2026-12-16.
- **R3. [✓] GND pieces stitched at one end only.** Added GND vias at (140.0, 143.4) in the F.Cu island
  by U2's divider, (131.95, 151.8) at the end of the B.Cu sliver and (124.4, 119.6) in the B.Cu region
  above TP3.
- **R4. [✓] `power_plan.md`** updated for SMAJ6.5A, 2.55k / 6.01 V and 330 Ω.
- **R5. [✓] 6 V numbers corrected** in the section above: 6.23 V worst case, 19.1 mA, 2S headroom.
  The schematic notes now match: the 6 V rail notes, the 330 Ω / 270 Ω signal notes (H743, 19.1 mA),
  the root sheet's regulator line and the electronics rail's 4.92 V formula (with P16's edit).
- **R6. [✓] Inductor rating vs current limit.** Folded into P12 above; accepted with one servo per rail.
- **R7. [✓] Accepted:** DNP C24–C26 still get paste (harmless blobs, nothing bridges); ESC1/ESC2 MP
  pads 0.7 mm from the top edge (order with JLC edge rails).
- Clean: the TPS5430 6 V design (ripple, loop 5–12 kHz crossover, ESR zero, min on-time, ratings),
  TVS, FT pins on every servo/motor line, INA226, all voltage ratings, gerbers vs board, every CPL
  rotation (D5/D6 C169450 needs no fix), BOM/LCSC, courtyards, PB1 30-pin match and heights, the
  renamed rails' copper. DRC: 0 errors, 0 unconnected, 0 parity; ERC: 0.
