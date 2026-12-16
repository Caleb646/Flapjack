# V4 FC Board Production Review

**Date:** 2026-12-15
**Board:** `Design/V4/fc_brd/fc_brd.kicad_pcb` at commit 3fcf8aa
**Manufacturer:** JLCPCB, Standard PCBA, 5 PCBs with 2 assembled

Five read-only reviews were run on the board, schematic, production files and firmware:

- fabrication and solder mask;
- silkscreen and placement orientation;
- MCU and electrical;
- layout against manufacturer guidance, including the USB impedance check;
- firmware against the V4 pin map.

**[✓]** marks a finding that was checked directly against the board, netlist, firmware or JLCPCB. Unmarked items are the reviewers' findings. Coordinates are KiCad mm.

Item numbers are stable. Tick items off rather than renumbering.

## A. Must fix before ordering (board changes)

- [x] **1. [✓] The 5 V power paths are too thin.** *Fixed 2026-12-15; DRC and schematic parity are clean.*
  - **`+5V_PWR`:**
    - A B.Cu pour over PB1 pins 1/3/5 and an F.Cu pour from C110 and C109 to U104 pin 3. Both pours are solid-connected at priority 2.
    - The two pours are joined by 3 vias: (136.33, 154.49), plus new ones at (135.79, 155.20) and (135.26, 155.75).
  - **`VBUS`:**
    - J4 drops through 2 new vias at (152.45/152.95, 133.72) onto a 0.8 mm B.Cu run to a via at C111 (149.40, 136.60).
    - From there it crosses the U108 +5V feed on F.Cu at 0.6 mm, to 2 vias at (144.95, 141.10/141.80).
    - It continues on a 0.8 mm B.Cu run to 2 vias at U104 (142.15, 155.44 and 140.90, 156.78).
  - **`+5V`:**
    - U104 pin 7 to C112 is now 0.4–0.45 mm, and C112 to C128 is 0.6 mm.
    - There is a second via at (144.95, 154.75), and the B.Cu run to the buck/U108 split is 0.6 mm.
  - **Via counts:** a follow-up pass brought every power layer change down to about 0.4 A per via or less, at worst case. All vias are 0.45/0.2 mm, rated about 0.5–0.6 A each with JLCPCB's ~18 µm plating.

    | Crossing | Vias | Worst case |
    |---|---:|---:|
    | `+5V_PWR` at PB1 → C109 | 4 | 1.7 A |
    | `VBUS` at J4 | 3 | 1 A |
    | `VBUS` at C111 | 3 | 1 A |
    | `VBUS` at (144.95, 141.1) | 3 | 1 A |
    | `VBUS` at U104 | 3 | 1 A |
    | `+5V` at C112 | 4 | 1.5 A |
    | `+5V` at U108 | 3 | 1.17 A |

  - **Remaining necks:** U104's own 0.3 mm pins, and the 0.187 mm stubs at J4 A9/B4, which carry half the USB current. The 0.4 mm B.Cu run to U108 is unchanged; it is good for about 1.2 A against U108's 1.17 A limit.
  - `+5V_PWR` (PB1 pins 1/3/5 to U104) is 0.25 mm trace throughout. The whole load climbs through one 0.2 mm via at (136.33, 154.49).
  - `VBUS` is 0.25 mm, narrowing to 0.187 mm at J4. Its 11.5 mm run on B.Cu has one via at each end, at (144.95, 141.10) and (142.15, 155.44).
  - The mux output (`+5V`) narrows to 0.187 mm for about 1.8 mm at U104 pin 7.
  - Realistic load is about 1.7 A, and the mux is rated 2.5 A. A 0.25 mm trace carries about 0.9 A at a 10 °C rise.
  - Fix: pours or traces of at least 0.8 mm, with 3–4 vias at each layer change.
- [x] **2. [✓] The buck's input capacitors are too far from the regulator.** *Fixed 2026-12-15; DRC and schematic parity are clean.*
  - **C29 (10 µF):** moved to (156.55, 147.65), right beside C30. Its +5V pad is 2.85 mm from U2 pin 6 and its GND pad 2.97 mm from pin 4.
  - **C30 (2.2 nF):** stays closest, as the high-frequency cap.
  - **C28:** moved 0.65 mm right, to (158.65, 145.60), to clear C29's courtyard.
  - **PGND:** pin 4, C30.2 and C29.2 now sit on a solid F.Cu GND pour (priority 3) with 6 GND vias. The pin 6 feed is widened to 0.4 mm.
  - **Cleanup:** removed C29's old +5V stub and GND stub. The old GND via at (159.30, 150.25) stays as stitching.
  - **Original finding:** TI SLVSFP4B §10.1 calls this loop the most critical part of the layout.
  - C28 and C29 (10 µF) are 4.3–4.6 mm from U2 VIN (pin 6). Only C30 (2.2 nF) is close, at 1.3 mm.
  - PGND (pin 4) reaches ground through a 0.2 mm trace and one via at (155.00, 148.40).
  - The grounds of output caps C31–C34 are 9–11 mm from PGND, through thermal reliefs and the In1 plane.
  - Fix: a 10 µF across VIN/PGND next to U2, and a short, wide PGND path to a via cluster.
- [x] **3. [✓] J4 has the wrong LCSC number.** *Fixed 2026-12-15.*
  - J4 now reads MPN `USB4105-GF-A-120` and LCSC `C5184243` in `usb_power.kicad_sch` and on the board. The change was synced through the MCP; parity is clean and ERC shows 0 errors.
  - GCT's USB4105 drawing (rev B4) confirms the suffix is only the shell stake length: none = 0.95 mm, `-060` = 0.60 mm, `-120` = 1.20 mm.
  - All variants share one recommended PCB layout, so the existing footprint is correct. The 1.20 mm stakes do not protrude through the 1.6 mm board. This settles `plan.md`'s "confirm the peg length" note.
  - The BOMs in `jlcpcb/`, `nextpcb/` and Downloads still carry C3020560 until they are regenerated (item 66).
  - It is C3020560 (USB4105-GF-A), which had 8 in stock on 2026-12-15.
  - The plan specifies C5184243 (USB4105-GF-A-120), which has 6,196 in stock and uses the same footprint.
  - The old number is in `usb_power.kicad_sch` and in the board's J4 fields, so both the JLCPCB and NextPCB BOMs carry it.
- [x] **4. [✓] There are no labels on the board.** *Fixed 2026-12-15 (top side; PB1 skipped).*
  - Added 29 F.SilkS labels: 0.8 mm text with 0.15 mm strokes, and 1.0 mm for "GPS" and J5's "1". Labels are from the FC's side, so TX is the MCU output.
    - J1: two staggered rows under the pins (SDA RX 5V / GND SCL TX), plus "GPS".
    - J3: GND RTS CTS RX TX 5V beside the pins, plus "TELEM".
    - J2: GND RX TX 5V, plus "RC".
    - J5: "1" beside pin 1, plus "DEBUG".
    - SW2 and SW3: BOOT, RST. D1–D3: CM7, CM4, FLT. D4–D6: 3V3, 5V, USB.
  - Moved 13 reference designators out of the way: J1, J2, J5, C129, U108, D2, R135, D5, R138, R139, C104, U102, C103.
  - DRC: 0 silk violations, 0 unconnected, 0 parity.
  - PB1 is deliberately not labelled. It is on the bottom and hidden once the boards are stacked, and the schematic documents it. Labelling it would need mirrored text, which the MCP's `add_board_text` cannot do.

  Original finding — the board had no free text on any layer. Nothing marked:
  - J1 GPS pins: 5V, TX, RX, SCL, SDA, GND;
  - J2 RC pins: 5V, TX, RX, GND;
  - J3 TELEM pins: 5V, TX, RX, CTS and the rest;
  - J5: "1", SWD;
  - PB1 functions;
  - SW2 and SW3: BOOT0, RESET;
  - D1–D6 functions: power, heartbeat, fault.
- [x] **5. J5's pin-1 mark is inadequate.** *Fixed 2026-12-15 by item 4.*
  - It is a 0.35 mm square at (144.3, 101.65), between J5 pad 1 and C38, so it reads as belonging to C38.
  - The header is unshrouded, so the debug ribbon can go on backwards.
  - Fix: a clear "1" or a triangle.
  - Item 4 added a 1.0 mm "1" at (143.9, 100.2), level with pad 1 and outside the courtyard, so pin 1 is unambiguous.
  - The old 0.35 mm square is kept. It sits beside pin 1, and C38 is a non-polar ceramic, so it can't be misread as a polarity mark.
  - Removing the square would mean editing `fc_brd.pretty` and updating J5 from the library in the pcbnew GUI. The MCP can't delete footprint graphics.
- [x] **6. [✓] There is no board name, revision or date.** *Fixed 2026-12-15.*
  - Added F.SilkS text "FLAPJACK FC V4" (1.2 mm) and "2026-12-15" (1.0 mm) in the free area at (105.5, 146.6–148.7), above H3.
  - The PCB title block now has revision `V4` and date 2026-12-15. There's no MCP tool for this, so it was set in pcbnew's Page Settings dialog.
  - Gerber files now carry `%TF.ProjectId,fc_brd,…,V4*%`, and the job file's `Revision` is `V4`. DRC: 0 silk violations, 0 unconnected, 0 parity.
  - The schematic title block still has no revision. Gerbers don't read it.

  Original finding — the title-block revision was empty, so the Gerber job file said "rev?".
- [x] **7. U101 has a second, misleading mark.** *Fixed 2026-12-15.*
  - Removed the filled silk block from `Design/Lib/BMI323_BOS.kicad_mod` using KiCad python `FootprintLoad`/`FootprintSave`, then updated U101 from the library in pcbnew.
  - That update stripped U101's MPN, Manufacturer and LCSC fields. An MCP schematic-to-board sync restored them.
  - U101 now has only the `*` at pin 1. DRC: 0 unconnected, 0 parity.
  - V1, V2 and the V3 sensor board keep their own embedded copies of the footprint, so they are unchanged.

  Original finding:
  - The BMI323_BOS footprint has a filled silk block at about (122.65–122.91, 144.56–144.94), opposite pin 1, that reads as another pin-1 mark.
  - The correct `*` is at (118.97, 144.0).
  - Fix: remove the block from the footprint.
- [x] **8. [✓] D1 (green heartbeat LED on PE3) will be very dim.** *Fixed 2026-12-15.*
  - R134 is now 680R (C25130: UNI-ROYAL 0402WGF6800TCE, Extended, 689,317 in stock today), in `io.kicad_sch` and on the board. D1 now gets about 0.7 mA at Vf 2.8 V instead of about 0.3 mA.
  - The CDFER snapshot confirms NCD0603G1 is rated 2.6–3.6 V.
  - C25130 was already used by R135 and R141, and 2.2k (C25879) is still used by R136–R138, so the number of part types is unchanged.
  - The IO-sheet note now reads "About 0.6-0.7 mA each at the assumed Vf: green 2.8 V, blue 2.9 V, red 1.9 V." It was edited in eeschema, because the MCP can't edit schematic text.
  - Parity is clean and ERC shows 0 errors.

  Original finding:
  - NCD0603G1 (C84267) is an InGaN part rated 2.6–3.6 V, not the 2.0 V the schematic note assumes.
  - R134 (2.2 kΩ) gives it about 0.3 mA.
  - Fix: change R134 to 680 Ω (C25130). That value is already on the BOM, so it adds no part type.

## B. Should fix (cheap while the board is open)

- [x] **9. [✓] Only 33 GND vias on the whole board.** *Fixed 2026-12-15.*
  - Added 61 GND vias (0.45/0.2 mm), each with a 0.25 mm F.Cu stub from the pad. The board now has 103 GND vias and PTHs, up from 42 counting the item-1 additions.
  - A script picked each spot: within 1.8 mm of the pad, over the In1 GND plane, 0.13 mm from other-net copper on F.Cu and B.Cu, and at least 0.27 mm hole to hole.
  - Every decoupling-cap and sensor GND pad is now within 1.7 mm of a GND via, except:
    - C8: 2.8 mm.
    - C110: 2.6 mm.
    - U1 pins 48, 71, 113 and 135: 2.2–2.9 mm.
    - None of these had a legal spot any closer.
  - New distances for the parts in the original table:

    | Part | Before | After |
    |---|---|---|
    | C105/C106 (IST8310) | 13–16 mm | 0.6 mm |
    | C15/C16 | 12–14 mm | 0.6 mm |
    | C128 | 10.7 mm | 1.35 mm |
    | U108 | 8.6 mm | 0.95 mm |
    | C102 (BMI323) | 6 mm | 0.6 mm |
    | U104 | 5.2 mm | 1.1 mm |
    | C103/C104 (BMP581) | 4–5 mm | 0.6 mm |

  - Also added: U103 GND pins 5 and 11, the U102 GND pins, J1/J2/J3 signal GND, J5 GND pins 5/7/11, and J4's A1/A12 GND.
  - Still far from a GND via, but not decoupling: the LED cathodes, SW3, connector mounting pads, and pull resistors. They are fed through the F.Cu/B.Cu GND pours.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors.

  Original finding:
  - Distance from these grounds to the nearest GND via:

    | Part | Distance |
    |---|---|
    | C105/C106 (IST8310) | 13–16 mm |
    | C15/C16 | 12–14 mm |
    | C128 | 10.7 mm |
    | U108 | 8.6 mm |
    | C102 (BMI323) | 6 mm |
    | U104 | 5.2 mm |
    | C103/C104 (BMP581) | 4–5 mm |

  - Fix: a GND via at every decoupling-cap ground pad and around the sensors.
- [x] **10. [✓] Barometer SPI lines run under the Y1 crystal.** *Fixed 2026-12-15.*
  - Rerouted BARO_MOSI and BARO_MISO around Y1 on B.Cu.
  - The MCU-side vias now sit inside U1's pin ring, under the MCU body:
    - MISO: (115.6, 126.75).
    - MOSI: (116.15, 127.25).
    - The pins' F.Cu stubs run inward to them. The vias couldn't go west, because HSE_IN fans out right below the MOSI pin.
  - The U102-side vias are at (106.9, 127.39) for MISO and (105.37, 128.47) for MOSI. Both are more than 1 mm from Y1's courtyard.
  - The B.Cu legs run south around Y1, C2 and R1, then under the MCU's VDD caps (C3/C21/C22), on the far side of the In1 GND plane.
  - Each line is now about 23.5 mm long (re-review measurement; the first figure, 19.6 mm, was low). That is harmless at baro SPI rates.
  - No BARO_* copper (tracks or vias) now touches the courtyards of Y1, C2 or R1 on any layer. Before the change, both lines had tracks and vias inside Y1's courtyard on all four layers.
  - SCK, CS and INT were already outside the courtyard.
  - Two things still cross into these courtyards, both there before this change:
    - HSE_OUT runs inside Y1's courtyard. It is part of the oscillator, so this is expected.
    - NRST crosses R1's courtyard on F.Cu. It is a slow, mostly static line, so it was left alone.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors.

  Original finding:
  - BARO_MOSI runs on F.Cu between Y1's pads, from (108.67, 128.5) to (109.82, 128.5).
  - It drops through a via at (110.19, 128.13) under the crystal body.
  - BARO_MOSI and BARO_MISO also run under Y1 on B.Cu.
  - ST AN2867: no signals under or near the crystal.
- [x] **11. There are no test points.** *Fixed 2026-12-15.*
  - Added TP1–TP6, all bare 1.5 mm pads (`TestPoint:TestPoint_Pad_D1.5mm`) on the top side, which stays exposed when the boards are stacked. Each has a 0.8 mm silk label, and the TPx designators are hidden.

    | TP | Net | Position | Connection |
    |---|---|---|---|
    | TP1 | +5V | (125.8, 156.8) | sits on +5V copper |
    | TP2 | +3V3 | (115.8, 154.3) | sits on +3V3 copper |
    | TP3 | VDDA | (114.5, 139.25) | B.Cu link: via at (114.45, 136.8) on the VDDA island → via at (114.5, 138.35) touching the pad |
    | TP4 | VBUS | (128.3, 160.55) | sits on VBUS copper |
    | TP5 | +5V_EXT | (153.25, 115.0) | under TELEM, by J3/J2 |
    | TP6 | GND | (119.0, 154.25) | GND pour |

  - TP3 needs the B.Cu link because no free spot touches VDDA copper. FB2's +3V3 trace closes off the VDDA island on F.Cu.
  - The schematic symbols are in a new row on the Stack and Debug sheet: power symbols for the five rails, and a global label for +5V_EXT.
  - Moved three references out of the way: C22 to (112.85, 138.71), R9 to (116.3, 142.64) and J2 to (151.4, 121.3), left of J2's pin labels.
  - The footprints are excluded from the position file, so they don't reach the JLCPCB BOM/CPL. Those are built from the position file, and the NextPCB script skips parts without an LCSC number.
  - The symbols are excluded from the BOM (set in eeschema), and the footprints were synced to match.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors. ERC has the 4 baseline warnings and 0 errors.
  - TP2 (+3V3) and TP6 (GND) are 3.2 mm apart centre to centre, about 1.7 mm edge to edge. Probe them with care: a slipping probe can short +3V3 to GND.

  Original finding:
  - Nothing reaches +5V, +3V3, VDDA, VBUS, +5V_EXT or GND.
  - +3V3 and GND are reachable only on J5's 1.27 mm pins, and PB1 is hidden when the boards are stacked.
  - Bare SMD pads cost nothing on the BOM.
- [x] **12. The mounting holes have no copper keep-out.** *Fixed 2026-12-15.*
  - Added a custom DRC rule in a new `Design/V4/fc_brd/fc_brd.kicad_dru` file. Every zone now keeps 1.7 mm from H1–H4 (`memberOfFootprint('H*')`), so every pour stops at r = 3.3 mm from the hole centre, on all four layers.

    | Hole | Pour edge from centre (F / In1 / In2 / B) | Before |
    |---|---|---|
    | H1 | no pour / 3.30 / 3.30 / no pour | 1.80 on In1, In2 |
    | H2–H4 | 3.30 on all four | 1.80 on all four |

  - The +3V3 plane on In2 is now 1.7 mm from each hole wall, which clears a 5.5 mm M3 screw head (r 2.75).
  - The rule applies only to zones. Tracks and vias keep the normal hole clearance, so nothing had to be rerouted; the closest is H2's DBG_TX via, 3.33 mm from the centre.
  - The rule lives in the project, so later refills (KiCad, kicad-cli or the MCP) keep the keep-out without any rule areas being drawn.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors. ERC is unchanged.
  - A 7 mm M3 washer (r 3.5) still overlaps 0.2 mm of mask-covered pour. Use a nylon washer, or no washer, if the frame is conductive.

  Original finding:
  - H1–H4 (3.2 mm NPTH) have pours stopping 0.20 mm from the hole wall on all four layers. That includes **+3V3 on In2**.
  - A drill wander or a metal screw on a conductive frame risks a 3V3-to-GND short.
  - Screw heads also seat on mask over the GND pour.
  - Fix: a keep-out of about r = 3.3 mm, or at least 0.5 mm past the hole, on every layer.
- [x] **13. No IMU or magnetometer axis arrows on the silkscreen.** *Fixed 2026-12-15.*
  - Added X/Y arrows on F.SilkS for each sensor: filled polygons, 0.15 mm shafts, 0.8 mm letters.

    | Sensor | Arrows at | +X | +Y | +Z | Source |
    |---|---|---|---|---|---|
    | U101 BMI323 | (123.9–125.6, 148.3–151.4), below-right of the IMU, right of R142 | up (−Y on the board) | left | out of the top face (right-handed) | Bosch BST-BMI323-DS000-13, Fig. 42 p.210, with pin 1 per Fig. 36 p.206 |
    | U103 IST8310 | (99.4–102.3, 102.8–106.1), left of C105 | right | down | datasheet draws +Z out of the top face, so X/Y/Z is left-handed | iSentek IST8310 datasheet v1.2, 3D top view p.6, with pin 1 per Fig. 2 p.7 |

  - Both parts sit at rotation 0 with pin 1 top-left, the same as each datasheet's top view, so the arrows copy the datasheet directions directly.
  - The IST8310's datasheet axes are left-handed. The PX4 and ArduPilot drivers both negate Z to make the frame right-handed, so a V4 mag driver has to do the same before applying `MAG_ALIGN`.
  - The arrows show the die axes. The firmware's `IMU_ALIGN`/`MAG_ALIGN` for V4 still have to be measured with the six-face test, as `common/align.h` says.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors.

  Original finding:
  - There are no X/Y arrows for U101 or U103.
- [x] **14. Reference labels sit next to the wrong part.** *Fixed 2026-12-15.*
  - Every flagged label now sits beside its own part, or is hidden where no free silk touches the part. Some neighbouring labels had to move to make room; they also now sit beside their own parts.

    | Label | Now |
    |---|---|
    | D1, D2 | left of each LED |
    | D5 | hidden: it is the middle LED, between D4 and D6, with no free silk beside it. R138 is centred over its column above the 5V label |
    | R7 / R8 | R7 below R7; R8 above R8, with C20's label raised 0.5 mm. R120 and R121 are now right of their own parts (R121's label used to sit beside R120) |
    | R108, R109, R110 | a column left of the three parts, row-aligned. R103's label moved beside R103, and C103's label moved 0.6 mm left |
    | C22 | hidden: boxed in by C6, C21, C24 and U1's pins |
    | C23 | in the gap left of C23. C21's label is in the same gap beside C21, and C3's label is left of C3 (C21's label used to sit there) |
    | R1 | between C2 and R1 |
    | R10 | right of R10 |
    | R117 | left of R117 |
    | R118 | hidden: the middle of R117–R119; R117's label is left of the trio and R119's right |
    | R14 | below R14, left of U3's pin 1 |
    | U102 | upper-left of the baro (left of C103) |

  - R8, R120, R121, R108–R110, C21, C23 and R1 use 0.8/0.15 mm text, the same as the test-point labels, because 1.0 mm text doesn't fit at a 1.2 mm part pitch.
  - Positions, rotations and hides were set with the MCP. The nine sizes were set with a one-off pcbnew python script, approved because the MCP has no text-size tool; the diff for that step is exactly those nine `size` lines.
  - The three hidden labels stay on F.Fab for the assembly drawing.
  - DRC shows only the 3 baseline library issues, no silk_overlap or silk_over_copper warnings, 0 unconnected items and 0 parity errors.
  - Not addressed (not flagged): the LED resistor labels R134/R135 sit 3–4 mm right of their parts, past the CM7/CM4 text.

  Original finding:

  | Label | Problem |
  |---|---|
  | D1, D2 | Both sit above R134; D2's label is 3.8 mm from D2 |
  | D5 | Label between R137 and R138, 3.1 mm from D5 |
  | R7, R8 | R7 sits beside R120 and R121; R8's label is 3.5 mm from R8 |
  | R108, R109 | Stacked away from their column |
  | C22, C23 | 3.95 mm away, in the cluster around FB2 |
  | R1 | Sits beside C2 |
  | R10 | 4.8 mm away, at the U1 corner |
  | R117, R118 | 4.6 and 3.7 mm away |
  | R14 | 4.0 mm away |
  | U102 | Label sits above C103 |

- [x] **15. C128's polarity mark is ambiguous.** *Fixed 2026-12-15.*
  - Added a 1.0/0.15 mm "+" on F.SilkS at (145.48, 161.75), directly below pad 1 (+5V), outside the bracket.
  - Moved the C128 label 1 mm right, to (149.6, 161.92), so the "+" doesn't read as part of "C128".
  - The bracket is unchanged. It is the stock KiCad `CP_EIA-7343-20_Kemet-V` silk, closed on the + end.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors.

  Original finding:
  - It is the same three-sided bracket as the LED cathode marks, but on C128 it marks +. Add a "+".
- [x] **16. [✓] U108 /FAULT is not connected.** *Fixed 2026-12-15.*
  - U108 pin 4 now drives `EXT_FAULT` to `PH15` (EXTI15, a free line), with a 10 kΩ pull-up R143 to +3V3 (C25744, the board's existing 10k). The external pull-up keeps the pin defined without relying on firmware setting `GPIO_PULLUP`. The pin map row is in `plan.md`.
  - Schematic: the no-connect flags on U108 pin 4 and U1 `PH15` were removed with a one-off file edit, approved because the MCP cannot delete no-connects; the diff was exactly those two blocks. R143 sits beside U108 on the IO sheet, and a global label joins it to `PH15` on the MCU Ports E-I sheet.
  - Board:
    - Pad 4 was boxed in by the EXT_ILIM loop, so the lower half of the under-body GND track from U108 to C130 was removed. C130 GND keeps its own via at (150.25, 112.2), and U108 pin 2 keeps its via at (146.41, 109.0).
    - `/FAULT` leaves through a via under U108 at (148.5, 110.45), runs on B.Cu between the +5V and TX vias, and returns to F.Cu at (146.0, 114.3).
    - R143 sits at (144.2, 114.6) with its own +3V3 via. The trace runs to `PH15` under R143 at y 115.25.
  - That trace takes the room C13's GND pad needed for its top thermal spoke, so C13 pad 2 is now a solid zone connection, as Y1 and PB1 already were. This was set with a one-off pcbnew python script, approved because the MCP has no zone-connection tool; the diff is that one line.
  - C13's label moved below C13, because R143 now sits where it was.
  - DRC shows only the 3 baseline library issues, 0 unconnected items and 0 parity errors. ERC is at its baseline.
  - Firmware has no V4 target yet. When one is written, `PH15` needs a falling-edge EXTI, or a poll, to report a +5V_EXT current limit.
  - U2 PG and U104 ST are still not read, as accepted below.

  Original finding:
  - A current limit on +5V_EXT browns out the GPS and RC receiver together, with no signal to firmware.
  - Optional fix: route /FAULT to a spare EXTI pin with a 10 kΩ pull-up.
  - U2 PG and U104 ST are not read by the MCU either. That is acceptable.

## C. Order-form actions (no board change)

- [x] **17. Correct 8 rotations in JLCPCB's placement preview.** *Fixed 2026-12-15.*
  - Checked every BOM part (44 LCSC numbers, 121 placements) against the EasyEDA footprint JLCPCB places it with. JLCPCB's public part data gives that footprint's pads. Pads were matched by number, and by cathode / + for the LEDs and C128.
  - The corrections now live in the CPL rather than in the order form. `fc_brd/make_jlc.py` (new, the production generator from item 66, previously only a scratch script) applies them per LCSC number:

    | Ref | LCSC | KiCad | CPL now | Notes |
    |---|---|---:|---:|---|
    | U1 | C89597 | 0 | 270 | |
    | U3 | C97521 | 0 | 270 | |
    | U103 | C2683055 | 0 | 270 | |
    | U104 | C3235557 | 0 | 270 | |
    | U105 | C7519 | −90 | 180 | |
    | U108 | C55266 | 0 | 180 | |
    | J5 | C5307809 | 90 | 0 | |
    | C128 | C212713 | 0 | 180 | JLCPCB's polarity bar is on its pad 1; ours is + on pad 1 |
    | J4 | C5184243 | 90 | 90 | **New:** Mid X moves −1.302 mm. The MC-311D footprint's origin sits 1.302 mm from the GCT footprint's, so the connector would have been placed 1.3 mm off |

  - All eight review angles were right. J4's offset was not in the review.
  - Placed per the new CPL, every one of the 121 parts lands its pads on ours within 0.29 mm. The largest residuals, C128 and U108, are pad-length differences that are symmetric about the centre.
  - D1–D6 need no change. D3 and D6 (C2286, C2290) number the cathode as pad 2, but their CPL angles already put cathode on cathode; see item 18.
  - Still confirm U1, U105, J4 and C128 in the preview. The table assumes JLCPCB counts rotation counter-clockwise, as KiCad does. A wrong sense would show U1's pin 1 in the opposite corner.
  - The production files in `fc_brd/jlcpcb/` were not regenerated; that is item 66. Use `make_jlc.py`; its docstring has the commands.

  Original finding:

  | Ref | Package | CPL now | Expected |
  |---|---|---:|---:|
  | U1 | LQFP-176 | 0 | 270 |
  | U3 | SOIC-8 | 0 | 270 |
  | U103 | IST8310 LGA-16 | 0 | 270 |
  | U104 | TPS2116 SOT-583 | 0 | 270 |
  | U105 | USBLC6 SOT-23-6 | −90 | 180 |
  | U108 | TPS2553 SOT-23-6 | 0 | 180 |
  | J5 | FTSH-107 | 90 | 0 (180 also fits) |
  | C128 | polymer cap | 0 | 180 |

  - U105 is not 180°-symmetric: a wrong turn swaps GND and VBUS.
  - The table assumes JLCPCB counts rotation counter-clockwise, as KiCad does.
  - Confirm each part in the preview, with pin 1 or + where the KiCad footprint has it.
- [x] **18. Check D3 and D6 in the preview.** *Checked 2026-12-15; no change needed.*
  - JLCPCB's C2286 and C2290 do number the cathode as pad 2. Their EasyEDA symbols name pin 2 `K`, and their footprints draw the cathode bar on the pad 2 end. D1, D2, D4 and D5 (C84267, C2986058, C89811, C84269) have the cathode on pad 1, also marked on the footprint.
  - On our board every LED's pad 1 is the cathode, on GND. The anode is fed through its resistor.
  - At the current CPL angles JLCPCB's cathode lands on our GND pad for all six LEDs:
    - D3 at 90° puts K on the lower pad, at y 130.49.
    - D6 at 0° puts K on the left pad, at x 112.21.
  - So the CPL needs no LED correction (see item 17). In the preview, each LED's cathode mark should sit on the GND pad: the lower pad for D1–D3, the left pad for D4–D6.

  Original finding:
  - Their JLCPCB parts (C2286, C2290) number the cathode as pad 2.
- [x] **19. [✓] Edge rails and fiducials are required.** *Resolved 2026-12-15: order-form settings below; no board change.*
  - JLCPCB's rules, from the assembly terms (updated 2026-12-08) and the edge-rail help page (2026-09-09):
    - Part bodies must be at least 2.5 mm from the board edge.
    - Tooling holes, edge rails and fiducials are required for assembly.
    - Rails are at least 5 mm wide.
  - With "Edge Rails/Fiducials: Added by JLCPCB", the quote form adds **two** 5 mm rails on opposite edges: "on the shorter sides", growing the board to 80 × 70 mm. JLCPCB's fiducials and tooling holes go on those rails.
  - Our board is exactly 70 × 70 mm, so "shorter sides" does not pick a pair. State it in the assembly remark.
  - Re-measured to the courtyard (pads in brackets):

    | Edge | Parts | Courtyard (pads) | Rail |
    |---|---|---|---|
    | Bottom | D4, D5, D6 | 0.58 (0.88) mm | yes |
    | Top | J5 | 1.00 (1.32) mm | yes |
    | Left | SW2, SW3 | 1.36 (2.15) mm | no |
    | Left | D1–D3 | 1.97 (2.27) mm | no |
    | Right | C28 | 0.88 (1.18) mm | no |
    | Right | J4 | overhangs 1.07 mm | no |

  - Rails must go on the top and bottom edges. J4 overhangs the right edge, so no rail can go there. Top and bottom also hold the two closest parts, D4–D6 and J5.
  - Rails on all four edges would need a cut-out around J4, which means a customer-made panel. That is not worth it for 5 boards.
  - **Order form:**
    - Edge Rails/Fiducials: **Added by JLCPCB**.
    - Assembly remark: *"Please add the two 5 mm edge rails on the top and bottom edges (the 70 mm edges parallel to X in the Gerber). Attach them with a routed gap and mouse bites, not V-cut: copper comes within 0.25 mm of those edges. Do not add a rail on the right edge: the USB-C connector J4 overhangs it by about 1 mm."* (Mouse-bite wording added by item 27.)
  - Risk accepted: SW2, SW3, D1–D3 (left) and C28 (right) stay within 2.5 mm of edges with no rail. Those are the edges that lead and trail along the conveyor, not the clamped ones. If JLCPCB's DFM review objects, answer it there; moving edge parts is a board change outside this item.
  - Leave "Depanel boards & edge rail before delivery" off. The rails snap off by hand.
  - The rail fee for 4-layer boards is not shown without our Gerber; item 70 tracks `plan.md`'s cost note.

  Original finding:
  - JLCPCB requires 2.5 mm between part bodies and the board edge, and requires tooling holes, rails and fiducials.
  - Parts closer than 2.5 mm:

    | Edge | Parts | Distance |
    |---|---|---|
    | Bottom | D4, D5, D6 | 0.82 mm |
    | Top | J5 | 1.27 mm |
    | Right | C28 (moved by item 2) | about 1.2 mm |
    | Left | SW2, SW3 | 2.1 mm |
    | Left | D1–D3 | 2.22 mm |

  - The board has no fiducials.
  - Choose "added by JLCPCB" with rails on the **top and bottom** edges. J4 overhangs the right edge by about 0.6 mm by design.
- [x] **20. Choose "Tented" for via covering.** *Checked 2026-12-15: order-form setting, no board change.*
  - The board already tents vias front and back. No via overrides that: all 289 follow the board setting. "Tented" on the order form matches the files; it is JLCPCB's no-cost default.
  - Recount: 126 vias sit within 0.15 mm of a pad's mask opening (mask expansion is 0, so that is the pad outline). 2 just touch their own pad's opening:
    - the TP3 VDDA link via, by 0.071 mm;
    - a J4 A4/B9 VBUS via, by 0.028 mm.
  - Both are on the same net as the pad, and the overlap is smaller than the 0.125 mm annular ring, so no drill hole is exposed and no solder can wick into a via.
  - **Order form:** Via Covering: **Tented**.

  Original finding:
  - 65 vias sit within 0.15 mm of a pad's mask opening.
- [x] **21. Impedance control is not needed.** *Checked 2026-12-15: order-form setting, no board change.*
  - The routed pair is 0.23 mm wide with a 0.15 mm gap, 0.38 mm centre to centre, on F.Cu over In1 GND.
  - The coupled section runs about 13 mm from U1 to the USBLC6 / R115–R116 area.
  - JLC04161H-7628 puts 0.2104 mm of 7628 prepreg between F.Cu and In1. Hammerstad microstrip with IPC-2141 edge coupling and 35 µm copper gives:

    | εr | Z0 | Zdiff |
    |---|---|---|
    | 4.05 | 64.2 Ω | 97.4 Ω |
    | 4.4 | 61.9 Ω | 93.9 Ω |
    | 4.6 | 60.7 Ω | 92.0 Ω |

    All three are inside USB's 90 Ω ± 15 %.
  - At full speed (12 Mbit/s, edges of 4 ns or more) a 13 mm run is electrically short, so a controlled-impedance fee buys nothing.
  - **Order form:**
    - Impedance Control: **No**.
    - Still pick the **JLC04161H-7628** stackup (free), as `plan.md` says. The numbers above assume it.
  - JLCPCB's own impedance calculator is still not run (section H).

  Original finding:
  - The USB pair works out to about 90–97 Ω differential on the coupled section.
  - USB full speed (12 Mbit/s) is insensitive to this at 25 mm.
  - Keeping the JLC04161H-7628 stackup does no harm.
- [x] **22. Confirm hand-soldering of the parts left out of JLCPCB's files.** *Confirmed 2026-12-15: hand-soldered, as `plan.md` says.*
  - All four are excluded from the position file, so `make_jlc.py` leaves them out of the BOM and CPL. Per assembled board, buy and fit:

    | Ref | Part | Side | Notes |
    |---|---|---|---|
    | J1, J3 | JST SM06B-GHS-TB (GPS, TELEM) | top | SMD, 1.25 mm pitch, plus 2 mounting pads |
    | J2 | JST SM04B-GHS-TB (RC) | top | SMD, 1.25 mm pitch, plus 2 mounting pads |
    | PB1 | Samtec SFM-115-02-L-D-A | bottom | Only underside part; JLCPCB placing it would make this a double-sided assembly |

  - H1–H4 are bare M3 holes and need no part.
  - JLCPCB stocks both JST headers: SM06B-GHS-TB as C133065 (34,700 in stock, $0.26) and SM04B-GHS-TB as C189895 (36,265, $0.30). Both are Extended. Letting JLCPCB place J1–J3 would cost about $5 more per order. Declined: they stay hand-soldered.
  - **Changed 2026-12-16: JLCPCB places J1–J3.** The hand-buy spares cost as much as the loading fees, and the 1.25 mm GH headers are the hardest joints to hand-solder. Stock that day: C133065 33,962, C189895 35,789, both Extended. The schematic carries the LCSC numbers and the footprints are back in the position file. JLC's EasyEDA footprints match ours at the board's rotations; their origins sit 0.175 mm (SM06B) and 0.25 mm (SM04B) toward the mounting tabs, which `make_jlc.py` corrects. The JLC pads then land within 0.001 mm of ours. BOM: 46 lines, 124 parts. Gerbers are unchanged. PB1 stays the only hand-soldered part.
  - PB1 pins 1, 3 and 5 are solidly connected to the B.Cu +5V_PWR pour (item 1), so they take more heat. Use a larger tip and preheat if needed.

  Original finding:
  - J1, J2, J3, PB1 and H1–H4 are not in the BOM or CPL.
- [x] **23. Decide whether J5 is fitted.** *Decided 2026-12-15: fitted.*
  - J5 (FTSH-107-01-L-DV-K, C5307809, $3.68, 1,774 in stock) is the only access to SWD, SWO, `NRST` and the STLINK-V3 virtual COM port on USART1. First bring-up and bench debugging use it, as on V1. USB-C flashing needs firmware that does not exist yet, or DFU through BOOT0.
  - JLCPCB: no change. J5 is already in the BOM and CPL, with its rotation corrected in item 17.
  - NextPCB: the BOM's `DNP` mark on J5 is stale. Clear it when the NextPCB files are regenerated (item 66).

  Original finding:
  - Exclude it on the JLCPCB order, or clear its "DNP" mark in the NextPCB BOM.
- [x] **24. The BOM has 44 part types, against the plan's estimate of about 37.** *Checked 2026-12-15: no change; `plan.md` is updated in item 70.*
  - Still 44 types and 121 placed parts after items 1–23. R143 (item 16) reuses the 10k C25744.
  - JLCPCB library types, looked up 2026-12-15:

    | Type | Count | Parts |
    |---|---:|---|
    | Basic | 18 | 12 pF, 100 nF, 1 µF, 2.2 µF, 4.7 µF, 10 µF, 22 µF; 0 Ω, 1.5k, 2.2k, 5.1k, 10k, 15k, 100k; red and white LEDs; SW2/SW3; W25Q128 |
    | Preferred Extended | 5 | 2.2 nF, 470 nF, 680 Ω, 24k, yellow LED |
    | Extended | 21 | 10.7k, 3.40k, 30.1k; green, blue and amber LEDs; FB1, FB2; C128, J4, J5, L1; U1, U2, U101–U105, U108, Y1 |

  - The over-run on the plan's 37 comes from the 6 LED colours, the 3 precision divider/limit resistors and the 2 ferrite beads. The ICs, connectors and C128 have no Basic alternative.
  - No cheap swap found: JLCPCB's only Basic 0603 LEDs are the red and white already used. Its Basic green and yellow are 0805, and the 0603 green/blue/yellow alternatives (C72043, C72041, C72038) are out of stock. Cutting LED colours or re-picking divider values would be a design change, so it is left alone.
  - The real quotes stand: $270 at JLCPCB and $273 at NextPCB. Item 70 updates `plan.md`'s cost table and part-type count.

  Original finding:
  - The plan's cost table ($257) is out of date: the quotes were $270 (JLCPCB) and $273 (NextPCB).

## D. Warnings and potential issues on the board

- [x] **25. Thin silkscreen lines.** *Fixed 2026-12-15.*
  - 295 silkscreen lines in 126 footprints were 0.12 mm. They are now 0.15 mm, including the polarity and pin-1 marks on the LEDs, U1, the SOT-23s and C128.
  - The edit was a one-off pcbnew python script, because no kicad MCP tool sets line width. The user approved it for this item only.
  - The footprint libraries are unchanged, so "Update footprints from library" would put the 0.12 mm lines back.
  - DRC and ERC match the baseline (3 `lib_footprint_issues`; 3 `footprint_link_issues` + 1 `lib_symbol_issues`). No silk-over-copper or silk-overlap warnings appeared.
  - The 5 zero-width silk shapes are filled polygons (U102's pin-1 mark and 4 board graphics), so they print.

  Original finding:
  - About 300 lines are 0.12 mm, from stock KiCad footprints, below JLCPCB's 0.15 mm guidance. They may print faint.
- [x] **26. The board's own plot settings have `subtractmaskfromsilk no`.** *Fixed 2026-12-15.*
  - The board's plot settings now have `subtractmaskfromsilk yes`, so a GUI plot also clips silk at mask openings, as the CLI export does.
  - The edit was a one-off pcbnew python script, because no kicad MCP tool sets plot parameters. The user approved it for this item only. The diff is that one line.
  - DRC matches the baseline.
  - The CLI export still needs `--subtract-soldermask`: `kicad-cli pcb export gerbers` ignores the board's plot settings unless `--board-plot-params` is passed.

  Original finding:
  - The CLI export used `--subtract-soldermask`, so the current Gerbers are right.
  - A re-plot from the GUI would drop the subtraction.
- [x] **27. Pour-to-edge clearance is 0.25 mm** on all layers, against JLCPCB's 0.2 mm minimum: a thin margin. *Resolved 2026-12-15: order-form remark, no board change.*
  - JLCPCB's PCB capabilities page, Outline section, gives different minimums for copper to the board edge:

    | Edge type | Minimum |
    |---|---|
    | Routed | 0.2 mm |
    | Mouse-bite panel | 0.2 mm |
    | V-cut | 0.4 mm (edge position ±0.4 mm) |

  - The left and right edges stay routed, so 0.25 mm meets the rule there.
  - The top and bottom edges get JLCPCB's rails (item 19). Its docs don't say whether those rails are V-cut or mouse-bitten. A trial with a 0.5 mm edge rule found copper under 0.4 mm on both edges:
    - GND and +3V3 pours at 0.25 mm, on all 4 layers;
    - J1's two GND mounting pads, 0.35 mm from the top edge;
    - about 16 GND track segments by D4–D6, 0.33–0.47 mm from the bottom edge.
  - Decision: keep the board and ask for mouse bites. Item 19's assembly remark now asks for the rails to be attached with a routed gap and mouse bites, not V-cut.
  - If JLCPCB's DFM review insists on V-cut, make the board V-cut safe:
    - raise `min_copper_edge_clearance` to 0.5 mm and refill;
    - re-route the bottom-edge GND tracks by D4–D6;
    - move J1 about 0.15 mm inward.

  Original finding:
  - Pour-to-edge clearance is 0.25 mm on all layers, against JLCPCB's 0.2 mm minimum: a thin margin.
- [x] **28. Copper clearance drops to 0.1016 mm in places.** *Checked 2026-12-15: no change.*
  - JLCPCB's PCB capabilities page, Traces section, gives 0.09 / 0.09 mm (3.5 mil) minimum track and space for multilayer boards with 1 oz copper. It lists no surcharge. Our board rule is 0.1 mm, and DRC is clean against it.
  - A DRC trial at 0.127 mm, after items 1–27, finds 264 spots under that figure: 217 on F.Cu and 47 on B.Cu. The tightest is 0.1016 mm, at 77 spots.
  - The most common pairs:

    | Nets | Spots |
    |---|---:|
    | +3V3 / GND | 23 |
    | GPS_SCL / GPS_SDA | 10 |
    | FLASH_CS / SWDIO | 7 |
    | DBG_RX / DBG_TX | 6 |
    | FLASH_MISO / SWO | 5 |
    | BARO_SCK / GND | 5 |

  - All are slow signals or DC, so 0.1 mm has no crosstalk or voltage concern. The worst case is 5 V next to 3.3 V, against IPC-2221's 0.1 mm for 0–15 V on coated outer layers.
  - Mask expansion is 0, so every pad-to-track gap of 0.1 mm or more also meets JLCPCB's 0.09 mm from mask opening to track.
  - Widening these gaps would mean re-routing much of the board for margin that the fab doesn't need. Left alone.

  Original finding:
  - 269 spots are under 0.127 mm. All are above JLCPCB's 0.09 mm.
  - The tightest are SERVO1/SERVO5 and DBG_TX/DBG_RX on B.Cu, and IMU_INT near U101.
- [x] **29. The narrowest track is 0.112 mm** (90 segments), above JLCPCB's 0.09 mm. *Checked 2026-12-15: no change.*
  - The current count is 86 segments at 0.112 mm, 51 mm in total. Separately, one 0.3 mm VDDA neck-down is 0.125 mm wide. Everything else is 0.15 mm or wider.
  - Most of the 86 are neck-downs into fine-pitch pads: U1 31, U3 9, PB1 6, U102 5, J4 4, and a few each at U101, U103, U104 and U108. The longest run is 5.6 mm.
  - All are signal or sense nets carrying milliamps, such as SPI, I2C, SWD, CC1/CC2, `USB_VBUS` sense and HSE. None carries supply current.
  - JLCPCB's multilayer minimum is 0.09 mm, with ±20 % width tolerance. A 0.112 mm track finishes at 0.090–0.134 mm, so it stays at or above the minimum even at the low end.

  Original finding:
  - The narrowest track is 0.112 mm (90 segments), above JLCPCB's 0.09 mm.
- [x] **30. Vias and traces run under the sensors.** *Checked 2026-12-15: accepted, no change.*
  - Re-checked by testing each via and track against each part's F.Fab body outline. The review's list was from bounding boxes, which over-count diagonal tracks.

    | Part | Vias under the body | Foreign-net tracks under the body |
    |---|---|---|
    | U101 BMI323 | GND, IMU_SCK, IMU_MISO | SERVO7, SERVO8 on B.Cu |
    | U102 BMP581 | GND, BARO_SCK | none |
    | U103 IST8310 | GND, BATT_SDA, MAG_INT, MAG_RST | none |

  - On F.Cu, only the sensor's own pad nets run under each body. Every via under a sensor is that sensor's own fan-out, sits between pads rather than in one, and is tented.
  - The only foreign copper under a sensor is SERVO7 and SERVO8 on B.Cu under the BMI323. They are 1.6 mm below it, behind the In1 GND and In2 +3V3 planes, and carry at most 5 mA through R141/R142.
  - Under the IST8310 there are only its own I2C, interrupt and reset lines, which carry milliamp pulses. A 1 mA DC current 1 mm away makes 0.2 µT, against the part's 0.3 µT resolution, and these lines carry no DC.
  - Moving the vias out would mean re-doing three tight LGA fan-outs, so they stay.

  Original finding:
  - Vias and traces run under the sensors. Bosch and ST advise against this. The vias are tented, so there is no solder risk.
  - **BMI323:** the IMU_SCK via at (121.00, 144.67), and SERVO7, SERVO8, IMU_CS and IMU_SCK traces on B.Cu.
  - **BMP581:** the BARO_SCK via at (103.75, 125.73).
  - **IST8310:** the BATT_SDA via (105.32, 103.39) and the MAG_INT via (105.92, 103.29).
- [x] **31. The buck's VO trace (y = 149.6) passes 0.375 mm from L1's SW pad.** *Fixed 2026-12-15.*
  - The BUCK_VO line runs from L1 pad 2 to U2 pin 3. Its 0.25 mm route, re-done through the kicad MCP, is now (152.125, 147.75) → (151.6, 148.275) → (151.6, 150.1) → (147.6, 150.1) → (147.6, 148.7).
  - Gap to SW copper, before and after:

    | Section | Before | After |
    |---|---|---|
    | Horizontal run under L1 pad 1 | 0.375 mm | 0.875 mm |
    | Vertical leg beside the pad | 0.425 mm | 0.543 mm |

  - The 0.225 mm gap at U2's pins 2–3 is unchanged and set by the package's 0.5 mm pitch.
  - DRC with zone refill and schematic parity matches the baseline.
  - The saved zone fills are stale, here and since earlier MCP edits, so item 66 must refill them.
- [x] **32. The BMI323 is about 8.4 mm from PB1's body,** so plugging the boards together flexes the board near the IMU. *Accepted 2026-12-15: assembly procedure, no board change.*
  - The gap is courtyard to courtyard: U101 ends at y = 146.6 and PB1 starts at 155.0. The centres are 13 mm apart.
  - The placement is deliberate. `plan.md` (Placement, Sensors) moved U101 to (21, 45), below the STM32's IMU SPI pins, because the stack-centre spot (26, 27) is under the STM32.
  - PB1 sits on the H3–H4 row, 0.8 mm off the screw line. Force applied over PB1 therefore goes almost straight into the standoffs. Flex at the IMU comes from pressing elsewhere, or from screws pulling the board against a connector that is not fully seated.
  - Moving U101 would mean re-placing and re-routing the STM32 side, so the risk is handled in assembly:
    1. Seat PB1 first, with the H1–H4 screws loose. Press only over PB1, between H3 and H4, with the power board supported underneath. Never press at the board centre.
    2. Check that both boards sit flat on all four standoffs, then tighten the screws evenly. A gap at a standoff means the connector is not seated: reseat it rather than letting the screws pull the board down.
    3. Calibrate the IMU bias only after the stack is screwed together, so any residual stress is in the calibration.

  Original finding:
  - The BMI323 is about 8.4 mm from PB1's body, so plugging the boards together flexes the board near the IMU.
- [x] **33. H1 is 11.7 mm from the IST8310.** Use non-ferrous screws and standoffs. *Resolved 2026-12-15: hardware spec, no board change.*
  - Distances from U103's centre: H1 11.7 mm, H2 51.7 mm, H3 54.0 mm, H4 73.8 mm.
  - At 12 mm, a steel M3 screw and standoff bend the local field. Hard- and soft-iron calibration removes most of the error, but only while the steel stays in exactly the same place and magnetisation. A swapped or re-tightened screw breaks it. The magnetometer on the GPS module is unused, so the board's IST8310 is the only heading source.
  - Moving U103 or H1 is not an option: `plan.md` fixes both, H1 by the power board and U103 as the corner farthest from current loops.
  - **Hardware:** brass or nylon standoffs, with brass, nylon or titanium screws. Avoid "stainless" unless it is known to be non-magnetic: A2/304 becomes weakly magnetic when cold-worked. H1 is the one that matters. The rest are 50 mm or more away, but using the same parts everywhere avoids mix-ups.
  - `plan.md`'s mechanics line now says this.
  - Calibrate the magnetometer with the final screws fitted, after the stack procedure in item 32.

  Original finding:
  - H1 is 11.7 mm from the IST8310. Use non-ferrous screws and standoffs.
- [x] **34. The BMP581 vent is uncovered.** Add foam against prop wash. *Resolved 2026-12-15: assembly step, no board change.*
  - U102 is on the top side at (104, 126), the open face of the stack. Its courtyard is 102.6–105.4 × 124.6–127.4.
  - The nearest top-side parts are C103/C104 at 0.66 mm, R103 at 1.75 mm and Y1 at 2.57 mm. All are low passives or a crystal, so foam can sit over them too.
  - **After assembly and bench tests:**
    - Cover U102 with a piece of **open-cell** foam about 8 × 8 × 5 mm (polyurethane filter foam or the usual flight-controller baro foam). Closed-cell foam or tape would seal the vent and stop pressure reaching the sensor.
    - Glue the foam to the board around its edge, not on the sensor lid. The foam must not press on the part.
    - Keep conformal coating, glue and flux residue off U102's lid vent.
  - Prop wash then reaches the sensor only through the foam, which acts as a low-pass filter. Firmware can add the BMP581's own IIR filter on top.

  Original finding:
  - The BMP581 vent is uncovered. Add foam against prop wash.
- [x] **35. The IST8310 pin-1 dot at (104.35, 102.35) is only about 0.25 mm.** *Fixed 2026-12-15.*
  - U103's only silkscreen was a 0.1 mm open square with a 0.15 mm stroke. It is now a filled 0.6 mm dot at (104.05, 102.2), just outside the pin-1 corner. It clears the U103 and C105 labels, and partly covers the tented MAG_RST via, which is fine for silk.
  - The edit was a one-off pcbnew python script, because no kicad MCP tool draws silk shapes. The user approved it for this item only.
  - The footprint library is unchanged, so updating U103 from the library would bring the small square back.
  - DRC with zone refill and schematic parity matches the baseline.
- [x] **36. Add a GND via right at U105 pin 2** to strengthen the USB ESD path. *Checked 2026-12-15: already in place, no change.*
  - U105 sits at (149, 131.5), rotated 270°. Pin 2 (GND) is a 0.6 × 1.32 mm pad running y = 129.70–131.02.
  - A GND via (0.45/0.2 mm) already sits at (148.9, 129.41), off the pad's outer end. Its copper edge is 0.065 mm from the pad, joined by a 0.25 mm stub, so the ESD current reaches the In1 GND plane through about 0.3 mm of track plus one via.
  - Pin 2 also joins J4's ground directly, through the F.Cu track to (149.53, 128.0).
  - A second via can't go any closer:
    - via-in-pad is not allowed with tented vias;
    - the space between pins 2 and 5, under the body, holds CONN_DP on F.Cu and the CONN_DM via and B.Cu run at y = 131.5.

    A second via further out would cut inductance by well under half and is not worth re-routing the USB pair.

  Original finding:
  - Add a GND via right at U105 pin 2 to strengthen the USB ESD path.
- [x] **37. The USB pair geometry is uneven.** *Accepted 2026-12-15: no change.*
  - The STM32H743's OTG FS port is full speed only (12 Mbit/s, edges of 4 ns or more). At that speed, a 10 mm uncoupled section, the 4.45 mm hop to B.Cu and about 20 ps of skew are all electrically short.
  - There is no high-speed PHY on the board, so the geometry can never matter on V4. Item 21's 92–97 Ω coupled section stays as is.

  Original finding:
  - None of this matters at full speed (12 Mbit/s), but it would at high speed.
  - The last ~10 mm through R115, R116 and U105 is uncoupled, at about 120–128 Ω differential.
  - D− hops to B.Cu for 4.45 mm over the +3V3 plane, with 2 vias plus a stub via to B7.
  - Skew is about 3 mm (about 20 ps) counting the via barrels.
- [x] **38. No ESD protection or series resistance on the off-board lines.** *Accepted 2026-12-15: no change; handling rule added.*
  - The lines stay inside the airframe, and the MCU pins have their built-in ESD structures. Adding protection means a new part type per line group, or series resistors, which also slow the I2C edges on J1 and PB1.
  - **Handling rule:** plug and unplug the J1–J3 JST-GH leads and the PB1 stack only with the board and the power board unpowered: no USB and no battery. That removes the hot-plug case the finding is about.
  - Revisit for V5 if a port is ever brought out of the airframe. Put 680 Ω in series on J3's UART lines first, since that is the one most likely to be hot-plugged to a laptop adapter.

  Original finding:
  - This covers J1–J3 (UART, I2C) and PB1 (servo, motor, I2C).
  - It is acceptable inside an airframe; hot-plugging JST leads with 5 V present is the risk.
  - Optional: 680 Ω in series on the UART lines.
- [x] **39. The status LEDs run at about 0.6 mA.** *Accepted 2026-12-15: no change.*
  - Calculated currents at nominal Vf:

    | LED | Drive | Resistor | Current |
    |---|---|---|---|
    | D1 green (CM7) | GPIO 3.3 V | R134 680 Ω | ~0.7 mA |
    | D2 blue (CM4) | GPIO 3.3 V | R135 680 Ω | ~0.7 mA |
    | D3 red (fault) | GPIO 3.3 V | R136 2.2 kΩ | ~0.6 mA |
    | D4 yellow (+3V3) | +3V3 | R137 2.2 kΩ | ~0.6 mA |
    | D5 amber (+5V) | +5V | R138 2.2 kΩ | ~1.4 mA |
    | D6 white (VBUS) | VBUS | R139 1.5 kΩ | ~1.4 mA |

  - The green and blue LEDs have only about 0.4 V of headroom at 3.3 V. Even a much smaller resistor would make their brightness depend mainly on Vf spread, and every new value adds a part type.
  - The LEDs are for bench and pre-arm status. The first-flight goal (a held hover) does not depend on reading them outdoors.

  Original finding:
  - That is fine indoors and hard to see outdoors.
- [x] **40. B.Cu signals reference the +3V3 plane (In2), not GND.** *Accepted 2026-12-15: no change.*
  - In2 (+3V3) is a solid plane, tied to GND through the board's decoupling capacitors, so return current on B.Cu still has a low-impedance path. The fastest edges on B.Cu are SPI and SWD at a few ns over short runs, so a GND reference would change nothing measurable.

  Original finding:
  - That is fine at these edge rates.
- [x] **41. Copper cleanup, all cosmetic.** *Accepted 2026-12-15: no change.*
  - Acute or overlapping same-net junctions and near-zero-length segments are on the same net, so DRC passes and the fab merges them in the copper image. JLCPCB's DFM does not reject them.
  - Cleaning them would take KiCad's track cleaner, run through pcbnew python because no MCP tool does it. That edits hundreds of segments for no electrical change, so it is left alone.

  Original finding:
  - 26 same-net acute or overlapping junctions, for example GND at (153.72, 134.70) at 15°, and +3V3 at (141.28, 129.23) overlapping.
  - 16 near-zero-length segments.
- [x] **42. B_Paste carries 30 PB1 pads.** *Resolved 2026-12-15: handled in item 66.*
  - PB1 is hand-soldered and JLCPCB assembles the top side only, so the bottom paste layer is unused. Item 66 leaves `B.Paste` out of the Gerber zip. No bottom stencil gets made, and JLCPCB does not see bottom paste and ask whether the job is double-sided.

  Original finding:
  - That is harmless with a top-only CPL; the layer could be left out of the zip.
- [x] **43. J4's shell pins get top paste (paste-in-hole).** *Accepted 2026-12-15: no change.*
  - This is GCT's intended land pattern for the USB4105: the shell pins are pasted on top and reflowed through the hole. JLCPCB assembles the USB4105-GF-A-120 (C5184243) as an SMT part, and item 17 checked its CPL offset pad by pad.
  - The shared mask openings on the GND and VBUS pad pairs join same-net pads only.

  Original finding:
  - Its GND and VBUS pad pairs share mask openings by footprint design.
- [x] **44. The sensors are Standard-PCBA-only.** *Accepted 2026-12-15: no change.*
  - This is already decided in `plan.md` (Board, Assembly): Standard PCBA was chosen because of these sensors. Item 19's rails and item 24's quote assume Standard.

  Original finding:
  - The BMI323, BMP581 and IST8310 are listed "Standard Only" at JLCPCB, so Economic PCBA is impossible as designed.

## E. Electrical and bring-up warnings

- [x] **45. [✓] USB-only power with everything attached draws about 1 A.** *Accepted 2026-12-15: bench rule.*
  - **Bench rule:** when the power board is absent or unpowered, run the board from a USB-C supply rated 1.5 A or more, not a PC port.
  - Without loads on J1–J3 and +5V_EXT, the board alone draws far less. The 1 A figure includes the GPS, receiver and telemetry bridge on +5V_EXT.

  Original finding:
  - A plain PC port may current-limit, so use a 1.5 A USB-C supply on the bench.
- [x] **46. [✓] Under USB-only power, the board drives lines into the unpowered power board.** *Accepted 2026-12-15: firmware rule, no board change.*
  - Only SERVO7 and SERVO8 have series resistors (R141/R142, 680 Ω). SERVO1–6 and MOTOR1/2 go straight to PB1, so a pin driven high into an unpowered servo or ESC input is limited only by the GPIO's drive, tens of milliamps, and can back-power the ESC's MCU. The 2.2 kΩ I2C pull-ups can partly power the INA226 too. Pins held low inject nothing. *(Corrected 2026-12-15 by the re-review: the first version said the 680 Ω resistors limited every servo line.)*
  - *(Corrected again 2026-12-15 by the power-board review, [`power_review.md`](power_review.md) P2.)* On the FC, only SERVO7/8 have series resistors, but the power board puts 270 Ω in series with S1–S4 and MOTOR1/2 (R8–R13), so back-feed into an unpowered servo or ESC is at most about 10 mA. The INA226 is powered from the FC's +3V3 (PB1 pin 29), so it answers on USB alone and its answering proves nothing.
  - **Firmware rule (added to `plan.md`, Firmware changes):** don't drive the PB1 servo and motor pins high until the power board is known to be up, meaning the INA226 reads a bus voltage above 5.5 V. The TPS2116's ST output (`MUX_ST`) only reaches pull-up R119, not the MCU, so it can't be used for this. Today `DShotBB_Init` (`dshot.c:56-68`), the ESC configuration pass (`main.c:224-228`) and servo PWM start (`pwm.c:142-147`) all drive these pins at init, so V4 has to move them behind the INA226 check.
  - On the bench, USB-only runs without the power board attached avoid this completely.

  Original finding:
  - It drives the PB1 servo, motor and I2C lines.
  - For example, the 2.2 kΩ I2C pull-ups feed a fraction of a milliamp into the INA226's ESD diodes.
- [x] **47. [✓] If the power board browns out, USB takes the whole load,** *Accepted 2026-12-15: no change.*
  - This is the TPS2116's job: it fails over to VBUS so the MCU keeps running. If the USB source can't carry the load, VBUS sags and the board resets. That is no worse than the brown-out that started it, and in flight a power-board brown-out is already the bigger failure.
  - TPS2553 (U108) limits +5V_EXT to 1.17 A, so a short on J1–J3 can't take the USB port down further.

  Original finding:
  - including +5V_EXT at up to 1.17 A.
- [x] **48. ROM bootloader V9.0 needs an extra reset after power-on.** *Checked 2026-12-15: no board change; check on the first board.*
  - Confirmed in AN2606 Rev 71, Table 146 (STM32H74x/75x bootloader versions). Only V9.0 (0x90) lists "additional reset needed after power off/on", with "a pull up on PA11" as the workaround. V9.1 and V9.2 don't. AN2606 doesn't say which version ships on current parts. V9.0 also locks `PWR_CR3` until power-off (fixed in V9.1); `plan.md` Hazards covers that.
  - ST gives no resistor value. A 1.5 kΩ-class pull-up on D− would signal low speed. A weak one, 100 kΩ or more against the host's 15 kΩ pull-down, would not. That makes a fix possible on a V5 if V9.0 parts ever turn up.
  - Separately, V9.1 only, when USART1 is used: the bootloader also drives PB14's data out of PA9. On our board PA9 is the VBUS-sense divider's midpoint, so that is harmless.
  - **First board:** read the bootloader version with STM32CubeProgrammer, which reports it on connecting over USB DFU or UART. On V9.0, power-cycle and then reset once more before DFU.
  - Every bootloader version also requires the started image's initial stack pointer to be below RAM end − 16 bytes for its Go command. `cm7_flash.ld` puts `_estack` exactly at the end of RAM_D1, so lower it before starting an image through USB DFU (added to `plan.md`'s V4 target checklist).

  Original finding:
  - ST's workaround, a pull-up on PA11, cannot be used here: a pull-up on D− tells the USB host this is a low-speed device.
  - Read the bootloader version on the first board.
- [x] **49. PA3 (SERVO6) is pulled high while the ROM bootloader runs,** *Accepted 2026-12-15: bench rule.*
  - Confirmed and wider than stated. AN2606 Rev 71, Table 145, configures USART2 at start-up: PA3 (SERVO6) as RX with a pull-up, and PA2 (SERVO5) as TX. PA3 also has its own 10 kΩ pull-up (kept for the bootloader, `plan.md`), so it is high either way.
  - S5 and S6 only reach the power board's spare header path. `plan.md` already says to leave them off with the V3 power board.
  - **Bench rule:** with servos fitted to S5 or S6, remove the servo or the servo power before entering DFU.
  - PA2 idles high as push-pull TX only on V9.0; from V9.1 it stays an input until USART2 is detected. PA3 is RX with a pull-up on every version.
  - The bench rule can't be followed during unattended USB flashing. That's fine with the V3 power board, which has no S5/S6 headers, but a power board for eight servos will need a fix (for example, servo power switched by firmware).

  Original finding:
  - so a servo on it may twitch or drive to its end stop during DFU.
- [x] **50. Servos share timers, so they share frame rates.** *Accepted 2026-12-15: firmware constraint, recorded in `plan.md`.*
  - S1, S3, S5 and S6 share TIM5, and S2 and S4 share TIM8, so each group has one frame rate. ESCs and servos sit on different timers. Set each group to its slowest device's rate, for example 50 Hz analog servos with 333 Hz digital ones.
  - S7 and S8 share TIM3. `pwm.c` gives each timer one prescaler and a fixed 20 ms period, so per-group rates need new code (in `plan.md`'s checklist).

  Original finding:
  - S1 shares TIM5 with S3, S5 and S6; S2 and S4 share TIM8.
- [ ] **51. About 80 MCU pins are unconnected.** *Deferred 2026-12-15: firmware, recorded in `plan.md`.*
  - Setting unused pins to analog mode at start-up saves a little current and removes floating inputs. It goes in the V4 target's GPIO init.

  Original finding:
  - Firmware should set them to analog mode.
- [x] **52. The schematic's "VCAP unconfirmed" note can be cleared.** *Fixed 2026-12-15.*
  - DS12110 Rev 11, §6.3.2 / Table 15: CEXT = 2.2 µF ±20 %, ESR < 100 mΩ, on each VCAP pin. In LQFP176 the VCAP pins are 81 and 125 only. U1 pins 81 and 125 carry C19 and C20, 2.2 µF X5R each, which matches.
  - Also confirmed: the HSE note in `mcu_system.kicad_sch`. DS12110 Table 34 gives Gm_crit_max = 1.5 mA/V, and our 25 MHz crystal needs 0.83 mA/V.
  - Both schematic notes still say "unconfirmed". No kicad MCP tool edits or deletes schematic text, so the wording change waits for an eeschema session or an approved one-off edit.
  - **Done (2026-12-15):** a one-off file edit approved by the user, limited to the text strings, because no MCP tool edits schematic text. `power.kicad_sch` now reads "Value per DS12110 Table 15." `mcu_system.kicad_sch` now cites "DS12110 Table 34" for the HSE limit. ERC and parity match the baseline.

  Original finding:
  - DS12110 confirms two 2.2 µF caps on pins 81 and 125.

## F. Firmware (nothing blocks the board, but V4 won't run without it)

- [ ] **53. There is no H743 or V4 target.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes.

  Original finding:
  - `Firmware/target` has only `flapjack_v1` (H747) and `nucleo_h747zi`.
- [ ] **54. [✓] The clock tree stays at 64 MHz when HSE is set** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - (`platform/stm32h747/platform.c:197-255`, which keeps SYSCLK on HSI).
  - V4 needs 25 MHz /5 ×160 /2 = 400 MHz.
  - It also needs 48 MHz for USB (HSI48 + CRS, or PLL3Q) and a clock for USART6.
- [ ] **55. [✓] Init may fail on single-core silicon.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - `platform.c:38` waits on `RCC_FLAG_D2CKRDY` with no single-core guard. The single-core build has only run in Renode.
- [ ] **56. Switch the build to single core.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - Change `STM32H747xx` to `STM32H743xx` in `mcu.cmake`, with the H743 startup and system files.
  - Replace the C1/C2 reset flags (`platform.c:103-113`).
- [ ] **57. The WFI idle hook (`main.c:49-62`) drops SWD on real hardware** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - unless DBGMCU is set.
- [ ] **58. The linker script (`cm7_flash.ld:48`) still puts the app at 0x08000000 with 1 MB.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - The boot-stage plan needs 0x08020000.
- [ ] **59. Trap: copying the `flapjack_v1` target unchanged breaks V4.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - The MMC5983 driver drives PF4, which holds the IST8310 in reset.
  - `flapjack_v1.h` would leave RC on PB10/PB11 (dead on V4) and flash on SPI3.
  - `drivers/profiles/default.cmake` needs IST8310 and BMP581 selected.
- [ ] **60. There is no I2C driver; only bus IDs exist** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - (`core/ids.h:81-84`).
  - It needs a per-bus lock, because the IST8310 and INA226 share I2C2.
  - The IST8310 also needs single-measurement triggering, because the mag task waits on PF3.
- [ ] **61. [✓] The servo driver is fixed at 2 servos** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - (`target/target.h:42`). The timer-handle array in `pwm.c:28-44` overruns if a third timer is added.
- [ ] **62. The UART driver can't run the telemetry port.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - It has no USART6 (`uart.c:29-44, 97-99`).
  - Flow control is hard-coded off.
  - It has no DMA, and receives with one interrupt per byte.
  - 3 Mbaud is +1% off with a 100 MHz kernel clock.
- [ ] **63. USB needs firmware work.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - Add the PCD HAL to `mcu.cmake`, enable `USB33DEN`, and add a CDC class.
  - Turn hardware VBUS sensing off and read PA9 as a GPIO. The 3.0 V divider may sit below OTG's session-valid threshold.
- [ ] **64. Still to write:** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

  Original finding:
  - NOR-flash driver (`drivers/st/flash/` is NAND-only);
  - BMP581, INA226 and LED drivers;
  - boot stage;
  - watchdog.
- [ ] **65. Re-measure `IMU_ALIGN` and `MAG_ALIGN` on V4.** *Deferred 2026-12-15: V4 firmware bring-up; does not block the order.*
  - Recorded in `plan.md`, Firmware changes, V4 target checklist.

## G. Process and files

- [x] **66. Regenerate the production files after any board change.** *Regenerated 2026-12-15; Gerbers again after the item 80 label moves. Redo after any later board change.*
  - **JLCPCB** (`fc_brd/jlcpcb/`):
    - Gerbers from `kicad-cli pcb export gerbers --no-x2 --subtract-soldermask --check-zones`. `--check-zones` refills the stale pours.
    - Layers: F/In1/In2/B.Cu, F.Paste, F/B.Silkscreen, F/B.Mask, Edge.Cuts. `B.Paste` is left out (item 42).
    - Drill as Excellon, mm, PTH and NPTH files separate.
    - `fc_brd_gerbers.zip` holds 12 files.
    - BOM and CPL from `make_jlc.py`: 44 lines, 121 parts.
  - **NextPCB** (`fc_brd/nextpcb/`):
    - The BOM was rebuilt from the JLCPCB BOM, keeping the earlier manufacturer data.
    - J5's `DNP` is cleared (item 23).
    - J4 corrected: the old file still had the superseded USB4105-GF-A (C3020560), now USB4105-GF-A-120 (C5184243).
    - R143 is on the 10k line.
    - The centroid (CSV and XLSX) uses KiCad's own rotations, without JLCPCB's library corrections, and matches the BOM's 121 parts.
  - All six files are copied to `~/Downloads`, replacing the 2026-12-15 morning versions.

  Original finding:
  - The files in `~/Downloads`, `fc_brd/jlcpcb/` and `fc_brd/nextpcb/` go out of date. Generate the JLCPCB BOM and CPL with `fc_brd/make_jlc.py` (item 17), and clear J5's `DNP` in the NextPCB BOM (item 23). The zone fills saved in the board are stale after the MCP edits, so export the Gerbers with `--check-zones` (it refills), or refill and save first (item 31).
- [x] **67. Some outputs are uncommitted.** *Resolved 2026-12-15: kept untracked on purpose.*
  - `fc_brd/jlcpcb/` and `fc_brd/nextpcb/` are generated outputs. They are rebuilt from the committed board by item 66's commands, so they stay out of git, like the Gerbers in `Build/`. The copies in `~/Downloads` are what gets uploaded.
  - `fc_brd_2d_view.png` was a scratch render and is deleted.

  Original finding:
  - `fc_brd/jlcpcb/`, `fc_brd/nextpcb/` and `fc_brd/fc_brd_2d_view.png` are untracked.
- [x] **68. [✓] KiCad lock files exist for `fc_brd`,** *Resolved 2026-12-15.*
  - No KiCad process was running. `~fc_brd.kicad_pro.lck` was a stale lock from 2026-12-14, so it is deleted.

  Original finding:
  - so the project may be open in a KiCad window. Close it before editing the board.
- [ ] **69. Plan open item 4 remains:** compare IST8310 readings with motors and servos off and at hover. *Open 2026-12-15: a post-build test, tracked as `plan.md` open item 4; does not block the order.*
- [x] **70. Update `plan.md`'s cost table and its "no rails needed" note** (items 19 and 24). *Fixed 2026-12-15.*
  - `plan.md`, Board, Outline: rails and fiducials are required, added by JLCPCB on the top and bottom edges with mouse bites. The unverified "$25 engineering fee" line is gone.
  - `plan.md`, Parts and cost:
    - the part count is now 44 types (18 Basic, 5 Preferred Extended, 21 Extended);
    - the real quotes, $270 at JLCPCB and $273 at NextPCB, now supersede the estimate table.

## H. Couldn't be verified

- [ ] **71. Fit against the power board.** *Open 2026-12-15: needs the physical V3 power board; tracked as `plan.md` open item 1.*
  - The repo still has no V3 power-board layout. H1–H4 and PB1 match the V3 sensor board numerically, and that board mated with the power board.
  - **Before ordering:** dry-fit a 1:1 print of the F.Fab/Edge.Cuts layers on the V3 power board, checking the holes, PB1 and the J4 overhang.

  Original finding:
  - The repo has no V3 power-board layout. H1–H4 and PB1 match the V3 sensor board exactly.
- [x] **72. JLCPCB's rotation sign convention and LED tape orientation.** *Resolved 2026-12-15 by items 17 and 18; check the preview at order time.*
  - Item 17 checked all 44 LCSC footprints' EasyEDA origin and rotation against ours and baked 9 corrections into `make_jlc.py`. All 121 parts then land within 0.29 mm.
  - Item 18 checked that every LED's cathode lands on GND.
  - JLCPCB's placement preview remains the last check at order time, especially U1, U103, J4 and D1–D6.

  Original finding:
  - The placement preview settles both.
- [x] **73. The BMP581 on the BMP390 footprint.** *Checked 2026-12-15: accepted, no change.*
  - Pinout: matches. Bosch BST-BMP581-DS004 rev 1.13, Table 28, gives 1 VDDIO, 2 SCK, 3 VSS, 4 SDI, 5 SDO, 6 CSB, 7 INT, 8 VSS, 9 VSS, 10 VDD. That is the same numbering as our BMP390 symbol, and each pin's net is right.
  - Land pattern, Bosch §8.2 / Fig. 32 against ours:

    | | Size (radial × tangential) | Opposite-row centres | Radial extent |
    |---|---|---|---|
    | Package pad | 0.275 × 0.25 mm | 1.525 mm | 0.625–0.900 mm |
    | Bosch land (+25 µm a side) | 0.325 × 0.30 mm | 1.525 mm | 0.600–0.925 mm |
    | Ours | 0.279 × 0.254 mm | 1.575 mm | 0.647–0.927 mm |

  - Our lands are package-pad sized, without the +25 µm, and sit 25 µm further out. Each still overlaps 92 % of its package pad. Pitch (0.5 mm) and pad gap (0.246 mm, minimum 0.2) meet Bosch's rules.
  - An LGA this small self-centres on reflow, and JLCPCB X-rays the leadless parts. Reshaping ten 0.25 mm pads under a fanned-out sensor isn't worth the risk for a 25 µm difference. Revisit only if X-ray or the first boards show opens on U102.
  - The re-review found the real risk is stencil release, not pad overlap. With a 0.12 mm stencil our lands give an area ratio of about 0.55 (0.66 with 0.10 mm), against IPC-7525's 0.66. Bosch's land is only slightly better, at about 0.65, so reshaping the pads wouldn't fix it. **Order remark:** ask JLCPCB to X-ray U102 as well as the other leadless parts.

  Original finding:
  - `Design/V3/jlcpcb_parts.md` says the pinout is identical, but the pad sizes were not measured against Bosch's BMP581 land pattern.
- [x] **74. IST8310 pins.** *Checked 2026-12-15: matches; VPP floating accepted.*
  - Against iSentek IST8310 datasheet V1.8, §2.2:
    - every pin's net matches;
    - RSTN is pin 14 (MAG_RST);
    - pin 10 is C1 with the specified 4.7 µF (C107);
    - CAD0 and CAD1 are at VSS, giving I2C address 0x0C.
  - Pin 7 VPP is a test pin: "connection to DVDD is suggested, otherwise can be floating." Ours floats, which the datasheet allows.
  - Tying it to DVDD would mean removing the schematic no-connect, which no MCP tool can do, and adding a +3V3 via under the magnetometer. Left floating. Tie it to DVDD on V5.

  Original finding:
  - RSTN on pin 14, and VPP on pin 7 (marked no-connect), were not checked against the datasheet.
- [x] **75. L1's start-winding dot orientation.** *Checked 2026-12-15: orientation doesn't matter.*
  - Sunlord's WPN catalog (rev 2023/06/01) labels the dot on the WPN4020H only as "Mark". It defines no winding start or polarity and gives no orientation rule.
  - Our land matches Sunlord's recommendation: 1.1 × 3.7 mm pads with a 1.9 mm gap.
- [x] **76. Datasheet sources.** *Checked 2026-12-15.*
  - **D1 NCD0603G1:** NationStar's datasheet gives VF 2.5 / 3.0 / 3.6 V (min / typ / max) at 10 mA, and absolute maximum IF 20 mA.
  - **D2 Everlight 19-217/BHC:** VF 2.5–3.1 V at 5 mA, absolute maximum IF 10 mA.
  - At about 1 mA, their 680 Ω resistors keep both far below the limits. The item 39 currents stand, with Vf lower at these currents than the datasheet's test points.
  - **Alternate functions:** every AF number in `plan.md` matches DS12110 Rev 11, Table 10. Examples: TIM5 on PA0–PA3, AF2; TIM8 on PC6/PC7, AF3; TIM3 on PB0/PB1, AF2; TIM12 on PH6/PH9, AF2; USART6 on PG8/PG9/PG14/PG15, AF7; USART1 on PB14/PB15, AF4; USART3 on PD8/PD9, AF7; I2C1/I2C2, AF4; SPI1/SPI2/SPI5, AF5.

  Original finding:
  - D1's forward voltage comes from distributor listings, not the NationStar datasheet.
  - Some alternate-function numbers come from memory and the V3 CubeMX check, not the DS12110 tables.
- [x] **77. Not run or not confirmed:** *Resolved 2026-12-15 (two of three); the rail method stays an order-time question.*
  - **Impedance calculator:** JLCPCB's calculator, set to 4 layers, 1.6 mm, 1 oz outer, JLC04161H-7628, L1 over L2 and a 90 Ω non-coplanar differential pair with a 5.9 mil (0.15 mm) gap, gives a 9.74 mil (0.247 mm) track. Ours is 0.23 mm, about 93–94 Ω, which agrees with item 21. No impedance control is ordered.
  - **Bottom silkscreen:** rendered. It holds only PB1's reference and pin-1 dot, both legible and clear of pads.
  - **Rails on a 70 × 70 mm board:** the quote form says JLCPCB adds two 5 mm rails "on the shorter sides" (item 19). The assembly remark from items 19 and 27 asks for top and bottom rails with mouse bites. JLCPCB's DFM reply confirms or overrides this.

  Original finding:
  - JLCPCB's own impedance calculator was not run.
  - The bottom-side silkscreen was not rendered.
  - How JLCPCB adds rails for a board that is exactly 70 × 70 mm is unconfirmed.

## I. Re-review (2026-12-15)

The same five reviewers re-checked the board, schematic, production files and this list at commit
0ec6879. None found a blocker. What they raised and what was done:

- [x] **78. Capacitor `Spec` fields were wrong.** *Fixed 2026-12-15.*
  - C18–C25 and C28–C37 said X7R or X7S. JLCPCB lists every one of those LCSC parts as X5R, and C30 as 50 V rather than 25 V. The fields were corrected through the MCP and synced to the board. The BOMs use LCSC numbers, so they were already right.
- [x] **79. Firmware notes were wrong or missing.** *Fixed 2026-12-15.*
  - Item 46's resistor claim was corrected, and items 48–50 were filled in.
  - `plan.md`'s V4 target checklist gained:
    - `EXT_FAULT` handling;
    - USART1 receive DMA;
    - TIM3 for S7/S8;
    - DShot staying bit-banged;
    - the bootloader's stack-pointer limit.
- [x] **80. Reference labels.** *Partly fixed 2026-12-15.*
  - R134's and R121's labels were moved beside their own parts with the MCP. That also clears the R121/J2 text overlap.
  - Left as they are, because no free spot exists at the current text size:
    - R135's label sits 2.2 mm from its part, by "CM4";
    - C24's label sits inside U1's pin ring;
    - U102's label: moving it beside the part hits its own pin-1 mark.
  - Also left: D5, C22 and R118 stay hidden (item 14), D1 and D2 labels sit 0.3 mm from the routed left edge (not a rail edge), and J1's two label rows are close but readable in a render.
- [x] **81. 0.8 mm silk text is below JLCPCB's published 1.0 mm minimum.** *Accepted 2026-12-15.*
  - Affected: 36 free labels and 9 references, all with 0.15 mm strokes (JLCPCB's minimum stroke is 0.153 mm, so the stroke itself passes).
  - The labels are 0.8 mm because 1.0 mm doesn't fit at the 1.25 mm connector pitch or the 1.2 mm part pitch (item 14).
  - JLCPCB doesn't hold orders for small text; at worst some labels blur. Raising the J2, J3 and TP labels to 1.0 mm would need another one-off text-size edit, which hasn't been approved.
- [x] **82. Layout re-review notes.** *Recorded 2026-12-15.*
  - Item 73 gained the stencil area-ratio point and an X-ray order remark for U102.
  - Item 22 gained a soldering note for PB1's +5V pins.
  - Item 11 gained a probing note for TP2/TP6.
  - Item 10's trace length was corrected.
- [x] **83. Another schematic note needs new wording.** *Fixed 2026-12-15.*
  - The `stack_debug.kicad_sch` note says SERVO5/SERVO6 "end at test pads TP1 and TP2". Those are the power board's pads; this board's TP1/TP2 are now +5V and +3V3.
  - **Done:** reworded to "end at the power board's TP1/TP2 pads" in the same approved one-off edit as item 52.
